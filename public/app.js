// app.js: TinyFC Mission Control's page. It shows the board's status, the live readings and the 3D view.
// It exports a recording, erases the flash, starts bench recordings, sets up the axes and names the
// board.
// It talks to a TinyFC logger (firmware v3 to v7) through an ST-Link (stlink.js), over the SWD mailbox
// (the firmware's mailbox.h). decode.js, zip.js, attitude.js and view3d.js do the rest.
"use strict";
const { u32, hex8 } = StLink;

// ---------------- the board (logger.h, mailbox.h)

const RAM_BASE = 0x20000000;
const RAM_SIZE = 24 * 1024;
const LOG_MAGIC = 0x10C6E401;
const MAILBOX_MAGIC = 0x584F424D;
const UID_ADDRESS = 0x1FFF7550;

// The status block's words, in logstat_t's order
const LOG_FIELDS = ["magic", "state", "fault", "slot", "flight", "batt_mv_boot", "vdda_mv_boot", "nonblank0",
    "nonblank1", "trig_source", "pages_written", "imu_samples", "baro_samples", "dropped_pages", "max_queue",
    "flash_errors", "imu_overruns", "max_amag_mg", "recordings", "loop_max_us", "acc_x", "acc_y", "acc_z",
    "gyro_x", "gyro_y", "gyro_z", "p_raw", "t_raw", "batt_mv_now", "live_count", "fw_version", "fw_crc",
    "fw_size", "uid0", "uid1", "uid2",
    // v4. On v3 these words are whatever follows the block in RAM, so use them only from v4.
    "num_slots", "slot_size", "false_starts", "stop_reason", "reset_flags", "spi_timeouts", "adc_timeouts",
    "name0", "name1", "name2", "name3",
    "mount",                                                          // v5: the mounting (mountWord)
    "fl_state", "fl_agl_cm", "kf_h_cm", "kf_v_cms", "fl_axial_mg",    // v6: the shadow logic and Kalman filter
    "build_flags", "baro_bad",                                        // v7: the test build mark, bad barometer readings
    "imu_fifo_max"];                                                  // v7: the IMU FIFO's fullest level

// How many of those words each firmware's status block has. The words after it are other variables.
function fieldCount(fw) {
    if (fw >= 7) {
        return 56;
    }
    if (fw >= 6) {
        return 53;
    }
    if (fw >= 5) {
        return 48;
    }
    if (fw >= 4) {
        return 47;
    }
    return 36;
}

const BUILD_TEST = 2;    // logger.h BUILD_FLAGS: a test build, not for flying

// Fields that change only on events. Two quick reads must agree on them, because a bad cable can
// flip bits without any other sign.
const STABLE_FIELDS = ["magic", "state", "fault", "slot", "flight", "batt_mv_boot", "vdda_mv_boot", "nonblank0",
    "nonblank1", "trig_source", "recordings", "fw_version", "fw_crc", "fw_size", "num_slots", "slot_size",
    "false_starts", "stop_reason", "reset_flags", "name0", "name1", "name2", "name3", "mount",
    "build_flags"].map(name => LOG_FIELDS.indexOf(name));

// The board's states (logger.h)
const BOOT = 0;
const ARMED = 1;
const RECORDING = 2;
const FINISHING = 3;
const DONE = 4;       // holds a recording
const BENCH = 5;
const FAULT = 6;
const STATE_NAMES = ["BOOT", "ARMED", "RECORDING", "FINISHING", "DONE", "BENCH", "FAULT"];   // as in logger.h
const STATE_LABELS = ["Boot", "Armed", "Recording", "Finishing", "Done", "Bench", "Fault"];    // as shown
const LIVE_STATES = [ARMED, RECORDING, FINISHING, DONE, BENCH];
const MAILBOX_STATES = [ARMED, DONE, BENCH, FAULT];

// Trigger sources (logger.h)
const SOURCE_PC = 3;

// Stop reasons. Older firmware also used 4.
const STOP_REASONS = { 1: "landed", 2: "flash full", 3: "timer (bench)", 4: "flush timeout" };
const FAULTS = {
    1: "IMU did not configure",
    2: "barometer did not configure",
    3: "flash ID or protection bits wrong",
    5: "flash write error",
};
const FAULT_FLASH_CHIP = 3;

// Firmware v3 had two slots. From v4 the status block gives the layout.
const V3_SLOT_SIZE = 0x1FF800;
const V3_NUM_SLOTS = 2;

const MAILBOX_WINDOW = 8192;
const MAILBOX_HEADER_SIZE = 64;
const CMD_INFO = 1;
const CMD_READ = 2;
const CMD_BLANK = 3;
const CMD_ERASE = 4;
const CMD_TRIGGER = 5;
const CMD_SET_NAME = 6;
const CMD_SET_MOUNT = 7;
const ERASE_KEY = 0xE7A5E000;
const NAME_KEY = 0x4E414D45;
// The mailbox header's words. done_cmd is new in v7, and 0 before.
const MAILBOX_FIELDS = ["magic", "req_seq", "cmd", "arg0", "arg1", "key", "done_seq", "status", "r_addr", "r_len",
    "r_crc32", "r_value", "batt_mv", "flash_sr12", "busy_ms", "done_cmd"];
const MB_OK = 0;
const MB_BAD_CMD = 1;
const MB_FLASH_TIMEOUT = 6;
const MB_REFUSED_BUSY = 8;
const MAILBOX_STATUS = {
    0: "ok",
    1: "bad command",
    2: "bad arguments",
    3: "refused: wrong key",
    4: "refused: not on USB 5 V",
    5: "refused: flash protection bits set",
    6: "flash timeout",
    7: "flash command failed",
    8: "refused: board busy, or not allowed in this mode",
};

// Board names for firmware v3. From v4 the boards keep their own.
const BOARDS = {
    "007D0040-53465006-20353446": "Eagle",
    "002B003F-53465006-20353446": "Intrepid",
    "006C0041-53465006-20353446": "Challenger",
    "003B003F-53465006-20353446": "Antares",
    "00490040-53465006-20353446": "Falcon",
    "007E0041-53465006-20353446": "Orion",
};

// SWD clock in kHz. It starts at 4 MHz, and steps down after repeated bad blocks.
const SPEEDS = [4000, 1800, 950, 480, 240, 125];

const PAGE_SIZE = 256;
const PAGE_MAGIC = 0x4654;
const FLASH_CHIP_ID = 0xC84016;    // GD25Q32E

function sleep(ms) {
    return new Promise(resolve => setTimeout(resolve, ms));
}

// 4 little-endian bytes as a signed 32-bit number
function i32(bytes, i) {
    return u32(bytes, i) | 0;
}

function allErased(bytes) {
    return bytes.every(x => x === 0xFF);
}

function sameBytes(a, b) {
    return a.length === b.length && a.every((x, i) => x === b[i]);
}

// The 12-byte unique ID as text, like the decoders write it
function uidText(bytes) {
    return [0, 4, 8].map(k => hex8(u32(bytes, k))).join("-");
}

// ---------------- the app's state

const app = {
    link: null,                 // the StLink in use
    khz: SPEEDS[0],
    badBlocks: 0,
    retries: 0,
    slowing: false,             // the SWD clock was just lowered, so a reconnect is expected
    uid: null,
    logAddress: null,
    mailboxAddress: null,
    sequence: 0,
    status: null,               // the status block, read twice and checked
    flash: null,                // what the flash holds (readFlashInfo)
    lastFlashState: null,
    busy: null,                 // the job running now
    queued: null,               // the job waiting to run
    progress: "",
    exported: new Map(),        // recordingKey() to { now: downloaded in this session, ok: no problems found }
    partial: new Map(),         // "uid/slot" to the bytes downloaded so far, to resume after a drop
    confirm: null,              // the erase confirmation that is open: { uid, signature, text }
    renaming: null,             // the rename form is open: { uid }
    opening: false,             // an ST-Link is being opened, so don't start a second loop
    wantDisconnect: false,
    connectedAt: 0,             // when the ST-Link was opened (Date.now())
    loop: null,
    zeroAltitude: null,         // the live view's altitude zero, in m
    rateStart: null,            // where the IMU rate measurement started
    imuHz: null,
    lastLiveCount: null,
    lastLiveTime: null,
    summary: null,
    error: "",
};

function firmwareAtLeast(version) {
    return !!(app.status && app.status.fw_version >= version);
}

// How much of the flash the firmware checks blank before it records (logger.h BLANK_CHECK):
// 128 KB from v7, and 4 KB before.
function blankCheckSize() {
    if (firmwareAtLeast(7)) {
        return 0x20000;
    }
    return 4096;
}

// [the number of slots, the slot size]
function layout() {
    const status = app.status;
    if (firmwareAtLeast(4) && (status.num_slots === 1 || status.num_slots === 2)
        && status.slot_size > 0 && status.slot_size <= 0x400000) {
        return [status.num_slots, status.slot_size];
    }
    return [V3_NUM_SLOTS, V3_SLOT_SIZE];
}

// The name the board keeps in its own flash (v4), or else the list above. While the status can't be
// read (a bad moment on the wires), keep the last name read from this board. Then the title doesn't
// change to the list's name.
let lastName = { uid: null, name: null };

function boardName() {
    if (!app.status && lastName.uid === app.uid) {
        return lastName.name;
    }
    const name = nameFromBoard();
    if (app.status) {
        lastName = { uid: app.uid, name: name };
    }
    return name;
}

function nameFromBoard() {
    if (firmwareAtLeast(4)) {
        let name = "";
        for (const field of ["name0", "name1", "name2", "name3"]) {
            for (let i = 0; i < 4; i++) {
                const c = (app.status[field] >>> (8 * i)) & 255;
                if (c >= 32 && c < 127) {
                    name += String.fromCharCode(c);
                } else if (c) {
                    return BOARDS[app.uid] || null;    // not a name: use the list
                }
            }
        }
        if (name) {
            return name;
        }
    }
    return BOARDS[app.uid] || null;
}

// ---------------- SWD reads and writes. They reconnect once if the session dropped.

function unplugged() {
    const error = new Error("the ST-Link was unplugged");
    error.unplugged = true;
    return error;
}

async function ensureSwd() {
    if (!app.link) {
        throw unplugged();
    }
    if (app.link.swd) {
        return;
    }
    await app.link.connect(app.khz);
    if (app.busy && !app.slowing) {
        report("the connection to the board dropped and came back; carrying on", "warn");
    }
    app.slowing = false;
    // A reconnect in the middle of a job: check that it is still the same board. A moved cable must
    // not splice another board's flash into this download.
    if (app.uid) {
        const first = await app.link.read(UID_ADDRESS, 12);
        const second = await app.link.read(UID_ADDRESS, 12);
        let uid = null;
        if (sameBytes(first, second)) {
            uid = uidText(first);
        }
        if (uid !== app.uid) {
            app.link.swd = false;
            app.logAddress = null;
            app.mailboxAddress = null;
            throw new Error("a different board (or a garbled ID) answered after reconnecting: stopped");
        }
    }
}

// app.link is null while a dropped connection's loop winds down (useDevice waits for it). So its
// reads fail, and never use the next ST-Link.
async function readMemory(address, length) {
    await ensureSwd();
    return app.link.read(address, length);
}

async function writeWord(address, value) {
    await ensureSwd();
    return app.link.write32(address, value);
}

// The board ID, read so a bad cable can't give a wrong one. Two reads must match, and the wafer lot
// number (bytes 5 to 11, ASCII in ST's ID layout) must be printable. tfc.py uses the same rule.
async function readUid() {
    for (let i = 0; i < 3; i++) {
        const a = await readMemory(UID_ADDRESS, 12);
        const b = await readMemory(UID_ADDRESS, 12);
        const printable = a.slice(5, 12).every(c => c >= 0x20 && c <= 0x7E);
        if (sameBytes(a, b) && printable) {
            return uidText(a);
        }
    }
    throw new Error("board ID read back garbled 3 times running (check the wiring)");
}

function findMagic(ram, magic) {
    for (let i = 0; i + 4 <= ram.length; i += 4) {
        if (u32(ram, i) === magic) {
            return RAM_BASE + i;
        }
    }
    return null;
}

async function locate() {
    // Both blocks sit near the start of RAM. Read 1 KB first, and all 24 KB only if needed.
    let ram = await readMemory(RAM_BASE, 1024);
    if (findMagic(ram, LOG_MAGIC) === null || findMagic(ram, MAILBOX_MAGIC) === null) {
        ram = await readMemory(RAM_BASE, RAM_SIZE);
    }
    app.logAddress = findMagic(ram, LOG_MAGIC);
    app.mailboxAddress = findMagic(ram, MAILBOX_MAGIC);
    if (app.logAddress === null) {
        throw new Error("board answers, but no TinyFC logger in its RAM (other firmware, or still starting)");
    }
}

// One read of the status block, for the live values only. The other fields keep their last checked
// values.
const LIVE_FIELDS = ["acc_x", "acc_y", "acc_z", "gyro_x", "gyro_y", "gyro_z", "p_raw", "t_raw", "batt_mv_now",
    "live_count"];

async function readLive() {
    if (app.logAddress === null || !app.status) {
        return;
    }
    const bytes = await readMemory(app.logAddress, 4 * LOG_FIELDS.length);
    if (u32(bytes, 0) !== LOG_MAGIC) {
        return;
    }
    for (const field of LIVE_FIELDS) {
        app.status[field] = i32(bytes, 4 * LOG_FIELDS.indexOf(field));
    }
    // This board's IMU rate (935 to 947 Hz), from live_count over at least 5 s. The bench timer's
    // "of 120 s" uses it.
    const now = performance.now();
    const count = app.status.live_count;
    const start = app.rateStart;
    if (!start || start.uid !== app.uid || count < start.count) {
        app.rateStart = { uid: app.uid, time: now, count: count };
    } else if (now - start.time > 5000) {
        app.imuHz = (count - start.count) / ((now - start.time) / 1000);
    }
    feedAttitude();
    renderLive();
}

async function readStatus() {
    if (app.logAddress === null) {
        await locate();
    }
    const length = 4 * LOG_FIELDS.length;
    for (let k = 0; k < 3; k++) {
        const a = await readMemory(app.logAddress, length);
        const b = await readMemory(app.logAddress, length);
        // Compare only this firmware's own words.
        const have = fieldCount(u32(b, 4 * LOG_FIELDS.indexOf("fw_version")));
        const agree = STABLE_FIELDS.every(i => i >= have || u32(a, 4 * i) === u32(b, 4 * i));
        if (!agree) {
            continue;
        }
        const status = {};
        LOG_FIELDS.forEach((field, i) => {
            if (i < have) {
                status[field] = i32(b, 4 * i);
            } else {
                status[field] = 0;
            }
        });
        if (u32(b, 0) !== LOG_MAGIC) {
            app.logAddress = null;
            throw new Error("status block moved (board reset or reflashed)");
        }
        return status;
    }
    throw new Error("status block read differently 3 times running (check the wiring)");
}

// ---------------- the mailbox (mailbox.h)

// The mailbox header, as an object of MAILBOX_FIELDS
async function readMailboxHeader() {
    const bytes = await readMemory(app.mailboxAddress, MAILBOX_HEADER_SIZE);
    const header = {};
    MAILBOX_FIELDS.forEach((field, i) => {
        header[field] = u32(bytes, 4 * i);
    });
    return header;
}

// Write the request, with its sequence number last, then wait until the board answers.
async function request(command, arg0 = 0, arg1 = 0, key = 0, want = 0, timeoutMs = 10000) {
    if (app.mailboxAddress === null) {
        await locate();
    }
    if (app.mailboxAddress === null) {
        throw new Error("no mailbox in RAM");
    }
    let header = await readMailboxHeader();
    if (header.magic !== MAILBOX_MAGIC) {
        app.mailboxAddress = null;
        throw new Error("mailbox moved (board reset?)");
    }
    // An earlier request is still waiting: one that timed out, or another tool's. Let it finish, and
    // never write over it.
    const waitStart = Date.now();
    while (header.req_seq !== header.done_seq) {
        if (Date.now() - waitStart > 5000) {
            throw new Error("the board is still busy with an earlier request");
        }
        await sleep(20);
        header = await readMailboxHeader();
    }
    // Never reuse a sequence number, or one that a waiting request on the board uses (another
    // tool's, for example).
    let sequence = (Math.max(header.done_seq, header.req_seq, app.sequence) + 1) >>> 0;
    if (sequence === 0) {
        sequence = 1;
    }
    app.sequence = sequence;
    await writeWord(app.mailboxAddress + 8, command);
    await writeWord(app.mailboxAddress + 12, arg0);
    await writeWord(app.mailboxAddress + 16, arg1);
    await writeWord(app.mailboxAddress + 20, key);
    await writeWord(app.mailboxAddress + 4, sequence);
    const start = Date.now();
    try {
        return await waitForAnswer(sequence, command, want, timeoutMs, start);
    } catch (e) {
        // The request went out, so the board may have done it.
        e.written = true;
        throw e;
    }
}

async function waitForAnswer(sequence, command, want, timeoutMs, start) {
    while (true) {
        const header = await readMailboxHeader();
        if (header.magic !== MAILBOX_MAGIC) {
            app.mailboxAddress = null;
            throw new Error("mailbox moved (board reset?)");
        }
        // The board reset meanwhile. Its mailbox starts again from 0 (mbox_init), so no answer is coming.
        if (header.req_seq !== sequence && header.req_seq < sequence) {
            throw new Error("the board reset before answering");
        }
        if (header.done_seq === sequence) {
            // v7 says which command it answered. A different one means this isn't our answer (another
            // tool's request).
            if (header.done_cmd && header.done_cmd !== command) {
                throw new Error("the board answered a different request (" + header.done_cmd + ", not " + command + ")");
            }
            // v7 always names the command. 0 means it read none: it reset between our writes, and saw
            // only the number.
            if (firmwareAtLeast(7) && header.done_cmd === 0) {
                throw new Error("the board reset during the request");
            }
            let window = null;
            if (want) {
                window = await readMemory(app.mailboxAddress + MAILBOX_HEADER_SIZE, want);
            }
            return { header, window };
        }
        if (Date.now() - start > timeoutMs) {
            // Cancel it, so it never runs later.
            try {
                await writeWord(app.mailboxAddress + 8, 0);
                await writeWord(app.mailboxAddress + 20, 0);
            } catch (_) {
                // The link may be gone. The error below says what matters.
            }
            throw new Error("board did not answer request " + sequence);
        }
        await sleep(2);
    }
}

// A request that is safe to repeat (INFO, BLANK), tried up to 4 times
async function requestWithRetries(...args) {
    let lastError;
    for (let i = 0; i < 4; i++) {
        try {
            return await request(...args);
        } catch (e) {
            lastError = e;
            await sleep(100);
        }
    }
    throw lastError;
}

// `length` flash bytes at `address`, CRC-checked. A bad block is read again. Repeated garbled blocks
// (the wiring) step the SWD clock down. A busy or timed-out flash, or a board reset, is retried at the
// same clock. Another board stops it.
async function flashRead(address, length) {
    let last = "";
    for (let attempt = 1; attempt <= 8; attempt++) {
        let garbled = false;
        try {
            const { header, window } = await request(CMD_READ, address, length, 0, length, 10000);
            const status = header.status;
            // The flash is busy (6, 8): try again. Any other refusal (bad arguments) is a clear
            // answer, so don't retry.
            if (status !== MB_OK && status !== MB_FLASH_TIMEOUT && status !== MB_REFUSED_BUSY) {
                const error = new Error("read " + address.toString(16) + ": " + (MAILBOX_STATUS[status] || status));
                error.final = true;
                throw error;
            }
            const matches = header.r_addr === address && header.r_len === length
                && TinyZip.crc32(window) === header.r_crc32;
            if (status === MB_OK && matches) {
                app.badBlocks = 0;
                return window;
            }
            if (status === MB_OK) {
                last = "CRC/address mismatch";
                garbled = true;
            } else {
                last = MAILBOX_STATUS[status];
            }
        } catch (e) {
            if (e.final || e.unplugged) {
                throw e;
            }
            last = e.message;
            if (app.uid && await readUid().catch(() => app.uid) !== app.uid) {
                const error = new Error("a different board answered: connect again");
                error.final = true;
                throw error;
            }
        }
        if (garbled) {
            app.badBlocks++;
        }
        if (garbled && app.badBlocks % 2 === 0) {
            const slower = SPEEDS.find(k => k < app.khz);
            if (slower) {
                app.khz = slower;
                app.link.swd = false;
                app.slowing = true;
                report("SWD clock now " + slower + " kHz", "warn");
            }
        }
        // One read again is routine. Say so only when a block fails again.
        app.retries++;
        if (attempt >= 2) {
            report("block " + address.toString(16).toUpperCase().padStart(6, "0") + ": " + last
                + " (try " + attempt + " of 8)", "warn");
        }
        await sleep(50);
    }
    let advice = "";
    if (last.startsWith("CRC")) {
        advice = ": check the wiring";
    }
    throw new Error("block failed 8 times (" + last + ")" + advice);
}

// Whether a slot holds data, by the test the firmware uses before it records: its first BLANK_CHECK
// bytes (128 KB from v7). The board counts them (BLANK). Armed on the pad, the board refuses that,
// but it has just passed that same check to arm, so the first page is enough.
async function slotUsed(slot) {
    const base = slot * layout()[1];
    if (!firmwareAtLeast(4) || app.status.state === ARMED) {
        return !allErased(await flashRead(base, 4096));
    }
    return (await countNotBlank(base, Math.min(blankCheckSize(), layout()[1]))) > 0;
}

// The board counts the bytes that aren't FF.
async function countNotBlank(address, length) {
    const { header } = await requestWithRetries(CMD_BLANK, address, length, 0, 0, 10000);
    if (header.status !== MB_OK || header.r_addr !== address || header.r_len !== length) {
        throw new Error("blank check: bad reply");
    }
    return header.r_value;
}

async function readFlashInfo() {
    const uid = app.uid;
    const { header } = await requestWithRetries(CMD_INFO, 0, 0, 0, 0, 5000);
    if (header.status !== MB_OK) {
        throw new Error("flash info: " + (MAILBOX_STATUS[header.status] || header.status));
    }
    const slots = [];
    for (let k = 0; k < layout()[0]; k++) {
        slots.push(await slotUsed(k));
    }
    const flash = { id: header.r_value, sr: header.flash_sr12, slots: slots, rec: null };
    if (firmwareAtLeast(4) && slots[0]) {
        flash.rec = await peekRecording(0, layout()[1]);
    }
    if (app.uid !== uid) {
        return;    // unplugged, or another board meanwhile, so this is out of date
    }
    app.flash = flash;
    restoreSummary();
}

// What "exported" and the saved summary belong to: the recording itself. That is its header page's
// CRC, which covers its start time and board ID, so a new recording never shows as an earlier one.
// For firmware v3 (two slots) it is the slot.
function recordingKey(slot) {
    // Only slot 0 is peeked. No firmware from v4 has two slots.
    const recording = slot === 0 && app.flash && app.flash.rec;
    if (recording && recording.id) {
        return app.uid + "/" + recording.id;
    }
    return app.uid + "/slot" + slot;
}

// What's on the flash, as one string. It changes if a recording appears, goes or is replaced.
function flashSignature() {
    if (!app.flash) {
        return "";
    }
    return app.flash.slots.map((used, k) => {
        if (used) {
            return recordingKey(k);
        }
        return "-";
    }).join(",");
}

// The board's flash changed in a way we can't be sure of (an erase with no clear answer), so forget
// what we knew.
function forgetBoard(uid) {
    for (const key of [...app.exported.keys()]) {
        if (key.startsWith(uid + "/")) {
            app.exported.delete(key);
        }
    }
    for (const key of [...app.partial.keys()]) {
        if (key.startsWith(uid + "/")) {
            app.partial.delete(key);
        }
    }
    forgetSummary(uid);
    if (app.summary && app.summary.uid === uid) {
        app.summary = null;
    }
}

function u16(bytes, i) {
    return bytes[i] | (bytes[i + 1] << 8);
}

// What the recording on the flash is, from a few small reads instead of an export (logfmt.h).
// Page 0 is the header page: what started it, the battery at launch, and the launch time. The last
// written page, if it is the end page, gives the end time, the peak g and the dropped pages.
// Pages are written in order with nothing blank between them (false starts are erased). So a binary
// search for the first blank page finds the end, as the firmware does when it resumes.
async function peekRecording(base, size) {
    const pages = Math.floor(size / PAGE_SIZE);
    const first = await flashRead(base, PAGE_SIZE);
    if (u16(first, 0) !== PAGE_MAGIC || first[3] !== 1) {
        return { unreadable: true, id: hex8(TinyZip.crc32(first)) };    // it still has its own key
    }
    const recording = {
        id: hex8(TinyZip.crc32(first)),
        flight: u16(first, 4),
        source: first[16 + 41],
        battMv: u16(first, 16 + 24),
        tTrig: u32(first, 16 + 26),
    };

    // Page `low` is written. Page `high` is blank, or past the end.
    let low = 0;
    let high = pages;
    while (high - low > 1) {
        const middle = (low + high) >> 1;
        if (allErased(await flashRead(base + middle * PAGE_SIZE, 16))) {
            high = middle;
        } else {
            low = middle;
        }
    }
    // Full: the firmware stops when what its RAM queue holds (40 pages), plus a few, would no longer
    // fit. It keeps the last page for the end page.
    recording.pages = low + 1;
    recording.full = recording.pages >= pages - 48;

    const last = await flashRead(base + low * PAGE_SIZE, PAGE_SIZE);
    recording.resumed = !!(u16(last, 12) & 2);
    if (!recording.resumed && last[3] === 3 && low > 0) {
        // Before v7 the end page didn't carry RESUMED, but the page before it does.
        const before = await flashRead(base + (low - 1) * PAGE_SIZE, 16);
        recording.resumed = !!(u16(before, 12) & 2);
    }
    if (u16(last, 0) === PAGE_MAGIC && last[3] === 3) {
        recording.ended = true;
        recording.dropped = u32(last, 16 + 12);
        recording.peakG = u32(last, 16 + 32) / 1000;
        // The clock starts again after a reset, so a resumed recording has no length.
        if (!recording.resumed) {
            recording.seconds = ((u32(last, 16 + 28) - recording.tTrig) >>> 0) / 1e6;
        }
    }
    return recording;
}

// ---------------- actions

async function doExport() {
    // The flash now. The keys and the summary ID must be this recording's.
    await readFlashInfo();
    const stamp = timestamp();
    const name = boardName() || "unnamed";
    const uid = app.uid;
    const [slotCount, slotSize] = layout();
    let used = 0;
    app.retries = 0;

    for (let k = 0; k < slotCount; k++) {
        const label = "slot " + (k + 1);
        if (!(await slotUsed(k))) {
            report(label + ": empty");
            continue;
        }
        used++;
        const key = recordingKey(k);
        const base = k * slotSize;
        const end = base + slotSize;
        let earlier = app.partial.get(key) || new Uint8Array(0);
        if (earlier.length) {
            const start = await flashRead(base, MAILBOX_WINDOW);
            if (sameBytes(start, earlier.subarray(0, MAILBOX_WINDOW))) {
                report(label + ": resuming at " + (earlier.length >> 10) + " KB");
            } else {
                earlier = new Uint8Array(0);
                report(label + ": board changed since the last try; starting over", "warn");
            }
        }

        // The recording ends at the first blank page. Find it with a binary search of page blank
        // checks.
        app.progress = label + ": finding the end of the recording";
        let low = 0;
        let high = (end - base) / PAGE_SIZE;
        while (high - low > 1) {
            const middle = (low + high) >> 1;
            if (await countNotBlank(base + middle * PAGE_SIZE, PAGE_SIZE)) {
                low = middle;
            } else {
                high = middle;
            }
        }
        const recordingEnd = base + high * PAGE_SIZE;
        // Read to the end, plus one block that must be blank. If it isn't, the search was fooled, so
        // read on. A resume may already be past it.
        let stop = Math.min(end, base + (Math.ceil((recordingEnd - base) / MAILBOX_WINDOW) + 1) * MAILBOX_WINDOW);
        stop = Math.min(end, Math.max(stop, base + Math.ceil(earlier.length / MAILBOX_WINDOW) * MAILBOX_WINDOW));
        let buffer = new Uint8Array(stop - base);
        buffer.set(earlier);
        let got = earlier.length;
        const startTime = Date.now();
        const startBytes = got;

        while (base + got < stop) {
            const length = Math.min(MAILBOX_WINDOW, stop - base - got);
            const block = await flashRead(base + got, length);
            buffer.set(block, got);
            got += length;
            // A view, not a copy, kept for a resume
            app.partial.set(key, buffer.subarray(0, got));

            const kbPerS = (got - startBytes) / 1024 / Math.max((Date.now() - startTime) / 1000, 0.1);
            const total = stop - base;
            const leftS = Math.max(total - got, 0) / 1024 / kbPerS;
            app.progress = label + ": " + (got >> 10) + " of " + (total >> 10) + " KB ("
                + Math.floor(100 * got / total) + "%), " + kbPerS.toFixed(0) + " KB/s, about "
                + Math.floor(leftS / 60) + ":" + String(Math.floor(leftS % 60)).padStart(2, "0") + " left";
            render();

            if (base + got >= stop && stop < end && !allErased(block)) {
                stop = Math.min(end, stop + MAILBOX_WINDOW);
                const bigger = new Uint8Array(stop - base);
                bigger.set(buffer.subarray(0, got));
                buffer = bigger;
                report(label + ": data past the expected end; reading on", "warn");
            }
        }

        const data = buffer.subarray(0, got);
        const stem = stamp + "_" + name.replace(/[^A-Za-z0-9_-]/g, "_") + "_slot" + (k + 1);
        // One .zip: the .bin (the raw backup), the summary, the CSVs and a Burnout flight folder
        // (decode.js). It is one download, because a second automatic one makes Chrome ask
        // "download multiple files?". If that question is missed, nothing is saved.
        app.progress = label + ": making the CSVs";
        render();
        await sleep(0);
        let notes = [];
        if (mountSource() === "default") {
            notes = ["The mounting wasn't set on the board, so the sled's (+y,-z,-x) was assumed."];
        }
        const { files, sum } = TinyDecode.exportFiles(data, stem, stamp, k + 1, boardName(), mountingAxes(), notes);
        const zip = await TinyZip.make(files, (i, n) => {
            app.progress = label + ": packing " + i + " of " + n;
            render();
        });
        saveFile(stem + ".zip", zip, "application/zip");
        app.partial.delete(key);
        report("download started: " + stem + ".zip, " + (zip.size / 1048576).toFixed(1)
            + " MB (check it's in Downloads before erasing)", "ok");

        let id = null;
        if (app.flash && app.flash.rec) {
            id = app.flash.rec.id;
        }
        app.summary = { uid: uid, stem: stem, lines: sum.lines, ok: sum.ok, bench: !!sum.bench, id: id };
        saveSummary(app.summary);
        app.exported.set(key, { now: true, ok: sum.ok });
        if (!sum.ok) {
            report(label + ": the recording has problems (see the summary)", "warn");
        }
    }

    if (!used) {
        report("nothing recorded on this board");
    }
    if (app.retries) {
        let what = " garbled block was";
        if (app.retries > 1) {
            what = " garbled blocks were";
        }
        let advice = "";
        let tone = "";
        if (app.retries > 20) {
            advice = ": the wiring is marginal";
            tone = "warn";
        }
        report(app.retries + what + " caught by the CRC and read again" + advice, tone);
    }
    app.progress = "reading the flash";
    render();
    // The export itself is done, so a failure here isn't an export failure.
    try {
        await readFlashInfo();
    } catch (e) {
        if (!e.unplugged) {
            report("couldn't re-read the flash after the export: " + e.message, "warn");
        }
    }
}

async function doErase(confirmation) {
    const status = await readStatus();
    const uid = await readUid();
    if (uid !== confirmation.uid || status.state !== BENCH) {
        report("erase cancelled: not the same board in BENCH as when you confirmed", "bad");
        return;
    }
    app.status = status;
    // The flash now, against what the confirmation showed
    await readFlashInfo();
    if (flashSignature() !== confirmation.signature) {
        report("erase cancelled: the flash changed since you confirmed (a new recording?). Look, then erase again", "bad");
        return;
    }
    app.progress = "erasing the whole flash (about 12 s, up to 60 s)";
    render();

    // Never retried automatically
    let answer;
    try {
        answer = await request(CMD_ERASE, 0, 0, ERASE_KEY, 0, 90000);
    } catch (e) {
        // It may have erased, so what was exported is no longer known to be on the board.
        forgetBoard(confirmation.uid);
        report("erase: no clear answer (" + e.message + "). The chip may still be erasing: wait a minute; "
            + "the slots re-read when it's back", "warn");
        return;
    }
    const ok = answer.header.status === MB_OK;
    // busy_ms is set only by an erase that ran.
    if (ok) {
        report("erase: ok, " + answer.header.busy_ms + " ms", "ok");
    } else {
        report("erase: " + (MAILBOX_STATUS[answer.header.status] || answer.header.status), "bad");
    }

    if (ok) {
        app.progress = "blank check";
        render();
        const all = layout()[0] * layout()[1];
        forgetBoard(confirmation.uid);
        let header;
        try {
            ({ header } = await requestWithRetries(CMD_BLANK, 0, all, 0, 0, 60000));
        } catch (e) {
            report("blank check: no answer (" + e.message + "); the slots re-read when the board is back", "warn");
            return;
        }
        const good = header.status === MB_OK && header.r_addr === 0 && header.r_len === all && header.r_value === 0;
        if (good) {
            report("blank check: all blank", "ok");
            report("ready to fly: unplug, then connect the battery", "ok");
        } else {
            report("blank check: " + header.r_value + " bytes not erased", "bad");
        }
    }
    app.progress = "reading the flash";
    render();
    await readFlashInfo();
}

async function doTrigger(uidAtClick) {
    const status = await readStatus();
    const uid = await readUid();
    if (uid !== uidAtClick || status.state !== BENCH) {
        report("record cancelled: not the same board in BENCH", "bad");
        return;
    }
    const { header } = await request(CMD_TRIGGER, 0, 0, 0, 0, 5000);
    if (header.status !== MB_OK) {
        report("record: " + (MAILBOX_STATUS[header.status] || header.status), "bad");
        return;
    }
    // The board answers before its own blank check, and refuses with no message if the flash isn't
    // blank. So watch it start.
    const start = Date.now();
    while (Date.now() - start < 3000) {
        app.status = await readStatus();
        if (app.status.state === RECORDING || app.status.state === FINISHING) {
            report("bench recording started (120 s)", "ok");
            return;
        }
        await sleep(100);
    }
    // nonblank0 is the firmware's blank check. It stops at the first 64 bytes that aren't blank, so
    // it isn't a total.
    let why = "";
    if (app.status.nonblank0) {
        why = ": its first " + (blankCheckSize() >> 10) + " KB isn't blank";
    }
    report("record: the board didn't start" + why + ". Export, then erase first", "bad");
}

async function doRename(uidAtConfirm, name) {
    const status = await readStatus();
    const uid = await readUid();
    if (uid !== uidAtConfirm || status.state !== BENCH) {
        report("rename cancelled: not the same board in BENCH", "bad");
        return;
    }
    if (app.mailboxAddress === null) {
        await locate();
    }
    // A waiting request reads the window. Wait until it is done before writing the name there.
    // request() would wait too, but later.
    const waitStart = Date.now();
    while (true) {
        const words = await readMemory(app.mailboxAddress, 28);
        if (u32(words, 4) === u32(words, 24)) {
            break;
        }
        if (Date.now() - waitStart > 5000) {
            report("rename: the board is still busy with an earlier request; try again", "bad");
            return;
        }
        await sleep(20);
    }
    // The name goes in the window.
    const bytes = new Uint8Array(16);
    for (let i = 0; i < name.length; i++) {
        bytes[i] = name.charCodeAt(i);
    }
    for (let i = 0; i < 16; i += 4) {
        await writeWord(app.mailboxAddress + MAILBOX_HEADER_SIZE + i, u32(bytes, i));
    }
    const back = await readMemory(app.mailboxAddress + MAILBOX_HEADER_SIZE, 16);
    if (!sameBytes(back, bytes)) {
        report("rename: the name didn't write to the board's RAM cleanly (wiring?); try again", "bad");
        return;
    }
    const { header } = await request(CMD_SET_NAME, 0, 0, NAME_KEY, 0, 5000);
    if (header.status === MB_OK) {
        report("named " + name, "ok");
    } else if (header.status === MB_BAD_CMD) {
        report("rename: this firmware can't store a name (v4 needed)", "bad");
    } else {
        report("rename: " + (MAILBOX_STATUS[header.status] || header.status), "bad");
    }
}

// ---------------- the mounting
// Which chip axis lies along each rocket axis, as ["+y", "-z", "-x"] for rocket x, y, z (z is the
// nose). Firmware v5 keeps it on the board with the name (boardname.h). With older firmware it is
// kept in this browser.

const AXES_KEY = "tinyfc-axes";
const SLED = ["+y", "-z", "-x"];    // Orion's sled: the header strip toward the tail

// On the board, byte k is 0x80, plus 0x04 if minus, plus the chip axis (0 x, 1 y, 2 z), for rocket
// x, y and z.
function mountWord(axes) {
    let word = 0;
    axes.forEach((name, k) => {
        let byte = 0x80 | "xyz".indexOf(name[1]);
        if (name[0] === "-") {
            byte |= 4;
        }
        word |= byte << (8 * k);
    });
    return word >>> 0;
}

function mountingFromWord(word) {
    if (!word) {
        return null;
    }
    const bytes = [0, 1, 2].map(k => (word >>> (8 * k)) & 0xFF);
    if (bytes.some(byte => !(byte & 0x80) || (byte & 3) > 2)) {
        return null;
    }
    return bytes.map(byte => {
        let sign = "+";
        if (byte & 4) {
            sign = "-";
        }
        return sign + "xyz"[byte & 3];
    });
}

// The mounting saved in this browser, or null
function browserMounting() {
    try {
        return JSON.parse(localStorage.getItem(AXES_KEY)).axes || null;
    } catch (_) {
        return null;
    }
}

// Where mountingAxes() came from: "board", "browser" or "default"
function mountSource() {
    if (firmwareAtLeast(5)) {
        if (mountingFromWord(app.status.mount)) {
            return "board";
        }
        return "default";
    }
    if (browserMounting()) {
        return "browser";
    }
    return "default";
}

function mountingAxes() {
    if (firmwareAtLeast(5)) {
        return mountingFromWord(app.status.mount) || SLED;
    }
    return browserMounting() || SLED;
}

// The nose direction in words. The header strip (J1/J3) is the board's +x end. y and z are given as
// chip axes, because their directions on the board aren't checked against the IMU datasheet's
// drawing.
function noseWords(nose) {
    if (nose === "+x") {
        return "header strip toward the nose";
    }
    if (nose === "-x") {
        return "header strip toward the tail";
    }
    return "nose along chip " + withMinusSign(nose);
}

// Axis setup: stand the rocket (the board in its sled) nose-up and still. The axis that reads about
// +1 g or -1 g is the rocket's long axis. tfc.py uses the same rule.
async function doAxes(uidAtConfirm) {
    const status = await readStatus();
    const acc = [status.acc_x, status.acc_y, status.acc_z];
    let up = 0;
    for (let i = 1; i < 3; i++) {
        if (Math.abs(acc[i]) > Math.abs(acc[up])) {
            up = i;
        }
    }
    const others = [0, 1, 2].filter(i => i !== up).map(i => Math.abs(acc[i]));
    if (Math.abs(acc[up]) < 850 || Math.abs(acc[up]) > 1150 || Math.max(...others) > 350) {
        report("axis setup: not clearly one axis up (x " + acc[0] + ", y " + acc[1] + ", z " + acc[2]
            + " mg); stand it straighter", "warn");
        return;
    }
    const names = "xyz";
    let sign = "-";
    if (acc[up] > 0) {
        sign = "+";
    }
    const axes = ["+" + names[(up + 1) % 3], sign + names[(up + 2) % 3], sign + names[up]];

    if (status.fw_version >= 5) {
        const uid = await readUid();
        if (uid !== uidAtConfirm || status.state !== BENCH) {
            report("axis setup cancelled: not the same board in BENCH", "bad");
            return;
        }
        const { header } = await request(CMD_SET_MOUNT, mountWord(axes), 0, NAME_KEY, 0, 5000);
        if (header.status !== MB_OK) {
            report("axis setup: the board refused (" + (MAILBOX_STATUS[header.status] || header.status) + ")", "bad");
            return;
        }
        app.status = await readStatus();
        const kept = mountingFromWord(app.status.mount);
        if (kept === null || kept.join() !== axes.join()) {
            report("axis setup: the board didn't keep it; try again", "bad");
            return;
        }
        report("mounting saved on the board: " + noseWords(axes[2]), "ok");
    } else {
        localStorage.setItem(AXES_KEY, JSON.stringify({ axes: axes, measured_mg: acc, date: timestamp().slice(0, 8) }));
        report("mounting saved in this browser (firmware v5 keeps it on the board): " + noseWords(axes[2]), "ok");
    }
    applyMounting();
}

// The view and the roll reference follow the mounting whenever it changes.
let shownMounting = null;

function applyMounting() {
    const axes = mountingAxes();
    if (axes.join() === shownMounting) {
        return;
    }
    shownMounting = axes.join();
    if (view) {
        view.setMounting(axes);
    }
    if (attitude.ready) {
        attitude.resetHeading(...headingAxes());
    }
}

// One chip-axis reading in rocket axes. "-x" gives minus the chip x value.
function rocketAxis(status, name, kind) {
    const value = status[kind + "_" + name[1]];
    if (name[0] === "-") {
        return -value;
    }
    return value;
}

// ---------------- the connection loop
// One loop does everything, so USB transfers never interleave.

let jobs = [];

// A new board: forget everything about the one before.
function newBoard() {
    app.flash = null;
    app.lastFlashState = null;
    app.logAddress = null;
    app.mailboxAddress = null;
    app.sequence = 0;
    app.zeroAltitude = null;
    attitude.reset();
    app.lastLiveCount = null;
    // An open Erase or Rename was for the board before.
    app.confirm = null;
    app.renaming = null;
}

async function runJob(name, job, link) {
    app.busy = name;
    app.progress = "";
    render();
    app.queued = null;
    // Keep a phone's screen on during a job. A sleeping page stalls USB.
    await keepAwake(true);
    try {
        // Every job starts from a fresh status block. A job queued during a read error would otherwise
        // run with none, and guess the flash layout and the mounting.
        app.status = await readStatus();
        if (!MAILBOX_STATES.includes(app.status.state)) {
            const label = STATE_LABELS[app.status.state] || String(app.status.state);
            throw new Error("the board is " + label.toLowerCase() + " now");
        }
        await job();
        buzz(20);
    } catch (e) {
        const gone = e.unplugged || app.link !== link || e.name === "NotFoundError" || e.name === "NetworkError";
        let maybe = "";
        if (e.written && name !== "export") {
            maybe = ": it may have been done; check before trying again";
        }
        if (gone) {
            let advice = maybe;
            if (name === "export") {
                advice = " (press Export again after reconnecting: it resumes)";
            }
            report(name + " stopped: the ST-Link was unplugged" + advice, "bad");
        } else if (maybe) {
            report(name + ": no clear answer (" + e.message + ")" + maybe, "warn");
        } else {
            report(name + " failed: " + e.message, "bad");
            if (name === "export") {
                report("press Export again: it resumes where it stopped", "warn");
            }
        }
    }
    await keepAwake(false);
    app.busy = null;
    app.progress = "";
    app.lastFlashState = null;
}

async function mainLoop(link) {
    while (app.link === link) {
        // Disconnect between steps, never in the middle of a USB transfer or an action.
        if (app.wantDisconnect) {
            // This leaves debug mode. The board keeps running as it was.
            await app.link.close();
            dropDevice("disconnected: the ST-Link is free for other programs");
            return;
        }
        try {
            if (!app.link.swd || !app.uid) {
                await app.link.connect(app.khz);
                const uid = await readUid();
                if (uid !== app.uid) {
                    newBoard();
                    report("connected to " + uid, "ok");    // a reconnect to the same board isn't news
                }
                app.uid = uid;
                // Even the same board may have flown meanwhile, so read the flash again.
                app.lastFlashState = null;
            }

            if (jobs.length) {
                const [name, job] = jobs.shift();
                await runJob(name, job, link);
                if (app.link !== link) {
                    break;
                }
            }

            const status = await readStatus();
            app.status = status;
            app.error = "";
            // Erase and Rename both need BENCH.
            if (status.state !== BENCH) {
                app.confirm = null;
                app.renaming = null;
            }
            if (status.state !== app.lastFlashState && MAILBOX_STATES.includes(status.state)) {
                await readFlashInfo();
            }
            app.lastFlashState = status.state;
            applyMounting();
            feedAttitude();
            render();

            // Between full status checks (two reads that must agree), read the live values about 20
            // times a second for the 3D view. One read each, and nothing written. Stop as soon as a
            // job or a disconnect is waiting.
            const until = Date.now() + 450;
            while (Date.now() < until && app.link && !jobs.length && !app.wantDisconnect) {
                await sleep(45);
                if (LIVE_STATES.includes(app.status.state)) {
                    await readLive();
                }
            }
        } catch (e) {
            if (app.link !== link) {
                break;
            }
            app.error = e.message;
            app.status = null;
            app.link.swd = false;
            app.logAddress = null;
            app.mailboxAddress = null;
            // With no status, an open Erase or Rename can't be trusted any more.
            app.confirm = null;
            app.renaming = null;
            // Nor can what the flash held. Read it again once the board is back.
            app.flash = null;
            app.lastFlashState = null;
            render();
            await sleep(1000);
        }
    }
}

// One loop at a time, so USB transfers never interleave. After an unplug, the old loop may still be
// inside a wait. A new ST-Link is handed over only once it has ended. app.link stays null meanwhile,
// so the old loop can't use it.
async function useDevice(device) {
    if (app.link || app.opening) {
        return;
    }
    app.opening = true;
    const link = new StLink(device);
    try {
        await link.open();
    } catch (e) {
        app.opening = false;
        let hint = "";
        if (e.name === "SecurityError" || e.name === "NetworkError") {
            hint = " (is TinyFC Mission Control or CubeProgrammer using it?)";
        }
        report("could not open the ST-Link: " + e.message + hint, "bad");
        return;
    }
    if (app.loop) {
        await app.loop;
    }
    app.opening = false;
    app.link = link;
    app.connectedAt = Date.now();
    app.khz = SPEEDS[0];
    app.uid = null;
    report("ST-Link found: " + link.version);
    render();
    app.loop = mainLoop(link).finally(() => {
        app.loop = null;
    });
}

function dropDevice(why) {
    if (!app.link) {
        return;
    }
    app.link = null;
    app.status = null;
    app.uid = null;
    app.flash = null;
    app.busy = null;
    app.confirm = null;
    app.renaming = null;
    jobs = [];
    app.queued = null;
    app.wantDisconnect = false;
    app.error = "";
    report(why || "ST-Link unplugged");
    render();
}

// The screen wake lock for a job. The browser drops it whenever the page is hidden, so the page asks
// for it again on return.
let wakeLock = null;

async function keepAwake(on) {
    if (!on) {
        if (wakeLock) {
            wakeLock.release().catch(() => {});
        }
        wakeLock = null;
        return;
    }
    let lock = null;
    try {
        if (navigator.wakeLock) {
            lock = await navigator.wakeLock.request("screen");
        }
    } catch (_) {
        // No wake lock here. The job runs anyway.
    }
    if (!app.busy) {
        // The job ended while the lock was being granted.
        if (lock) {
            lock.release().catch(() => {});
        }
        return;
    }
    if (wakeLock && wakeLock !== lock) {
        wakeLock.release().catch(() => {});
    }
    wakeLock = lock;
}

document.addEventListener("visibilitychange", () => {
    if (document.visibilityState === "visible" && app.busy) {
        keepAwake(true);
    }
});

// ---------------- files

function timestamp() {
    const date = new Date();
    function two(n) {
        return String(n).padStart(2, "0");
    }
    return "" + date.getFullYear() + two(date.getMonth() + 1) + two(date.getDate()) + "_"
        + two(date.getHours()) + two(date.getMinutes()) + two(date.getSeconds());
}

// The last download's URL. It is kept until the next export, so a download held behind a browser
// prompt still finds it, however long the prompt waits.
let lastUrl = null;

function saveFile(name, data, type) {
    if (lastUrl) {
        URL.revokeObjectURL(lastUrl);
    }
    let blob = data;
    if (!(data instanceof Blob)) {
        blob = new Blob([data], { type: type });
    }
    const url = URL.createObjectURL(blob);
    lastUrl = url;
    const link = document.createElement("a");
    link.href = url;
    link.download = name;
    document.body.appendChild(link);
    link.click();
    link.remove();
}

// ---------------- the attitude and the 3D view

const attitude = new TinyAttitude.Attitude();
let view = null;
try {
    view = new TinyView.View(document.getElementById("c3d"));
    view.setMounting(mountingAxes());
    shownMounting = mountingAxes().join();
} catch (e) {
    console.warn("3D view unavailable:", e);
}

// A chip-axes vector from an axis name like "-x"
function chipVector(name) {
    const v = [0, 0, 0];
    let sign = 1;
    if (name[0] === "-") {
        sign = -1;
    }
    v["xyz".indexOf(name[1])] = sign;
    return v;
}

// The rocket's side (rocket x) and nose (rocket z) as chip-axes vectors, from the mounting
function headingAxes() {
    const axes = mountingAxes();
    return [chipVector(axes[0]), chipVector(axes[2])];
}

function feedAttitude() {
    const status = app.status;
    if (!status || !LIVE_STATES.includes(status.state) || status.live_count === app.lastLiveCount) {
        return;
    }
    const now = performance.now();
    let dt = 0;
    if (app.lastLiveTime) {
        dt = (now - app.lastLiveTime) / 1000;
    }
    const first = !attitude.ready;
    attitude.update([status.acc_x, status.acc_y, status.acc_z], [status.gyro_x, status.gyro_y, status.gyro_z], dt);
    if (first && attitude.ready) {
        attitude.resetHeading(...headingAxes());
    }
    app.lastLiveCount = status.live_count;
    app.lastLiveTime = now;
    if (view && attitude.ready) {
        view.setAttitude(attitude.q);
    }
}

// ---------------- the page

function byId(id) {
    return document.getElementById(id);
}

// Add a line to Activity. tone: "", "ok", "warn" or "bad".
function report(message, tone) {
    const line = document.createElement("div");
    const time = new Date();
    const timeText = document.createElement("time");
    const text = document.createElement("span");
    timeText.textContent = time.toTimeString().slice(0, 5);
    timeText.title = time.toTimeString().slice(0, 8);
    text.textContent = message;
    line.append(timeText, text);
    if (tone) {
        line.className = tone;
    }
    const log = byId("log");
    log.prepend(line);
    byId("logBox").hidden = false;
    // On a phone, Activity is at the bottom of the Board tab. A warning marks that tab until it is opened.
    if ((tone === "warn" || tone === "bad") && byId("app").dataset.tab !== "board") {
        byId("badgeLog").hidden = false;
    }
    if (tone === "bad") {
        buzz([30, 60, 30]);
    }
    while (log.childNodes.length > 80) {
        log.lastChild.remove();
    }
    // The newest six show. The rest are behind "Show all".
    const count = log.childNodes.length;
    byId("logMore").hidden = count <= 6;
    if (!log.classList.contains("all")) {
        byId("logMore").textContent = "Show all " + count;
    }
}

// Screen readers read the status and alert regions when they change, so write them only when the
// text does.
function setText(element, text) {
    if (element.textContent !== text) {
        element.textContent = text;
    }
}

function row(label, value, tone) {
    return "<div class='row'><span>" + label + "</span><span class='" + (tone || "") + "'>" + value + "</span></div>";
}

function escapeHtml(text) {
    const entities = { "&": "&amp;", "<": "&lt;", ">": "&gt;" };
    return String(text).replace(/[&<>]/g, c => entities[c]);
}

// ---------------- the flight summary
// It is kept in this browser for each board, and shown while that same recording (the same header
// page) is on the board. So it is still there after the app is closed and opened again.

const SUMMARY_KEY = "tinyfc-summaries";

function savedSummaries() {
    try {
        return JSON.parse(localStorage.getItem(SUMMARY_KEY)) || {};
    } catch (_) {
        return {};
    }
}

function storeSummaries(all) {
    try {
        localStorage.setItem(SUMMARY_KEY, JSON.stringify(all));
    } catch (_) {
        // Storage is full or blocked. The summary shows for this session only.
    }
}

function saveSummary(summary) {
    const all = savedSummaries();
    all[summary.uid] = summary;
    storeSummaries(all);
}

function forgetSummary(uid) {
    const all = savedSummaries();
    delete all[uid];
    storeSummaries(all);
}

// After the flash is read: bring back this board's summary if the recording on it is still the one
// exported.
function restoreSummary() {
    const recording = app.flash && app.flash.rec;
    const saved = savedSummaries()[app.uid];
    if (!recording || !recording.id || !saved || saved.id !== recording.id) {
        const shown = app.summary;
        if (shown && (shown.uid !== app.uid || !recording || shown.id !== recording.id)) {
            app.summary = null;
        }
        return;
    }
    app.summary = saved;
    // Downloaded in an earlier session
    if (!app.exported.has(recordingKey(0))) {
        app.exported.set(recordingKey(0), { now: false, ok: saved.ok });
    }
}

// A summary line "Label       value" as a tile: the leading number (with its unit) large, and the
// rest underneath
const UNITS = { "deg/s": "\u00B0/s" };

function tile(line) {
    const match = /^([A-Z][a-z]+(?: [a-z]+)?)\s{2,}(.*)$/.exec(line);
    if (!match) {
        return null;
    }
    const [, label, value] = match;
    if (label === "Board") {
        return null;    // shown underneath instead
    }
    if (label === "Shadow") {
        // Firmware v6: one decision per line
        return "<div class='tile wide'><div class='lab'>Flight logic (shadow)</div><div class='det'>"
            + value.split("; ").map(escapeHtml).join("<br>") + "</div></div>";
    }
    const number = /^(>?[\d.]+(?:-[\d.]+)?)\s?(m\/s|deg\/s|m|g|s|V)\b\s*(.*)$/.exec(value) || /^(OK)\b\s*(.*)$/.exec(value);
    const warn = label === "Reset" || (label === "Log" && !/^OK\b/.test(value));
    let big = "";
    let detail = value;
    if (number && !warn) {
        const hasUnit = number.length > 3;
        big = escapeHtml(number[1]);
        if (hasUnit) {
            big += "<small>" + escapeHtml(UNITS[number[2]] || number[2]) + "</small>";
            detail = number[3];
        } else {
            detail = number[2];
        }
        detail = detail.replace(/^,\s*/, "").replace(/^\((.*)\)$/, "$1");
    }
    let classes = "tile";
    if (!big || detail.length > 34) {
        classes += " wide";
    }
    if (warn) {
        classes += " warn";
    }
    let html = "<div class='" + classes + "'><div class='lab'>" + escapeHtml(label) + "</div>";
    if (big) {
        html += "<div class='big'>" + big + "</div>";
    }
    if (detail) {
        html += "<div class='det'>" + escapeHtml(detail) + "</div>";
    }
    return html + "</div>";
}

function summarySection() {
    const summary = app.summary;
    if (!summary || summary.uid !== app.uid) {
        return "";
    }
    const head = summary.lines.filter(line => !tile(line) && !/^Board\s/.test(line));
    const board = summary.lines.find(line => /^Board\s/.test(line));
    let html = "";
    if (head.length) {
        html += "<div class='sumhead'>" + head.map(escapeHtml).join("<br>") + "</div>";
    }
    html += "<div class='tiles'>" + summary.lines.map(tile).filter(Boolean).join("") + "</div>";
    html += "<div class='sumfoot'>" + escapeHtml(summary.stem) + ".zip";
    if (board) {
        html += " \u00B7 " + escapeHtml(board.replace(/^Board\s+/, ""));
    }
    return html + "</div>";
}

// ---------------- the live readings

// One readout cell: the value, the unit, and the marker's place on its bar (low to high)
function cell(id, text, unit, x, low, high, color) {
    let html = text;
    if (unit) {
        html += "<small>" + unit + "</small>";
    }
    byId("r" + id).innerHTML = html;
    const marker = byId("b" + id);
    if (x === null || !isFinite(x)) {
        marker.hidden = true;
        return;
    }
    marker.hidden = false;
    marker.style.left = Math.max(0, Math.min(100, 100 * (x - low) / (high - low))) + "%";
    marker.style.setProperty("--c", color);
}

// A number with its sign, "+" included
function signed(value, decimals) {
    if (value >= 0) {
        return "+" + value.toFixed(decimals);
    }
    return value.toFixed(decimals);
}

function renderLive() {
    const status = app.status;
    const live = !!(status && LIVE_STATES.includes(status.state) && status.p_raw > 0);
    if (!live) {
        for (const id of ["Alt", "Ax", "Rot", "P", "T", "V"]) {
            cell(id, "–", "", null);
        }
        byId("tilt").textContent = "–";
        byId("roll").textContent = "–";
        return;
    }
    const acc = mountingAxes().map(name => rocketAxis(status, name, "acc"));
    const pressurePa = status.p_raw / 64;
    const altitude = 44330.77 * (1 - Math.pow(pressurePa / 101325, 0.190263));
    if (app.zeroAltitude === null) {
        app.zeroAltitude = altitude;
    }
    const height = altitude - app.zeroAltitude;
    const axial = acc[2] / 1000;
    const rotation = Math.hypot(status.gyro_x, status.gyro_y, status.gyro_z) / 1000;
    const temperature = status.t_raw / 65536;
    const volts = status.batt_mv_now / 1000;

    cell("Alt", signed(height, 1), "m", height, -10, 10, "#2698ba");
    cell("Ax", signed(axial, 2), "g", axial, -4, 4, "#e8710a");
    let rotationDecimals = 0;
    if (rotation < 100) {
        rotationDecimals = 1;
    }
    cell("Rot", rotation.toFixed(rotationDecimals), "°/s", rotation, 0, 360, "#b45fd1");
    cell("P", (pressurePa / 100).toFixed(1), "hPa", pressurePa / 100, 950, 1050, "#2fa9cd");
    cell("T", temperature.toFixed(1), "°C", temperature, -10, 50, "#e8a33d");
    let supplyColor = "#3ccf6b";
    if (volts < 3.6) {
        supplyColor = "#ff6b78";
    }
    cell("V", volts.toFixed(2), "V", volts, 3.0, 5.2, supplyColor);

    if (attitude.ready) {
        const [side, nose] = headingAxes();
        const angles = attitude.angles(nose, side);
        byId("tilt").textContent = angles.tilt.toFixed(1) + "°";
        byId("roll").textContent = signed(angles.roll, 0) + "°";
    }
}

// ---------------- the side panel

const SOURCES = { 1: "launch (acceleration)", 2: "launch (barometer climb)", 3: "bench test" };
const JOB_TITLES = {
    export: "Exporting",
    erase: "Erasing",
    record: "Starting a recording",
    "axis setup": "Measuring the axes",
    rename: "Saving the name",
};

function voltsText(mv) {
    return (mv / 1000).toFixed(2) + " V";
}

// A real minus sign, for axis names like "-x"
function withMinusSign(text) {
    return text.replace("-", "\u2212");
}

// The status block at the top of the side panel: a title, one line of detail, and a bar while
// something runs. tone: idle, ok, busy, rec, warn or bad.
function hero(status) {
    if (!navigator.usb) {
        return { tone: "bad", title: "This browser can't use USB",
            sub: "TinyFC Mission Control needs WebUSB: Chrome or Edge on a computer, or Chrome on Android." };
    }
    if (!app.link) {
        return { tone: "idle", title: "Not connected", sub: "" };
    }
    if (app.busy) {
        const progress = app.progress.replace(/^slot 1: /, "");
        const percent = /\((\d+)%\)/.exec(progress);
        const left = /about (\S+) left/.exec(progress);
        if (!percent) {
            return { tone: "busy", title: JOB_TITLES[app.busy] || app.busy, pct: undefined, sub: progress || "" };
        }
        let sub = percent[1] + "%";
        if (left) {
            sub += " \u00B7 " + left[1] + " left";
        }
        return { tone: "busy", title: JOB_TITLES[app.busy] || app.busy, pct: Number(percent[1]), sub: sub };
    }
    if (!status) {
        if (app.error) {
            return { tone: "bad", title: "Looking for the board", sub: "" };
        }
        return { tone: "idle", title: "Looking for the board", sub: "on the SWD wires" };
    }

    const exported = exportState();
    if (status.fault) {
        let sub = FAULTS[status.fault] || "code " + status.fault;
        if (exported === "none") {
            sub += " \u00B7 recording not exported yet";
        }
        return { tone: "bad", title: "Fault", sub: sub, subTone: "bad" };
    }
    let next = "";
    if (app.queued) {
        next = " \u00B7 " + app.queued + " next";
    }

    switch (status.state) {
    case BOOT:
        return { tone: "busy", title: "Starting up", sub: "checking the flash" };

    case ARMED:
        return { tone: "ok", title: "Armed", sub: "recording starts at 2 g for 0.1 s, or a 10 m climb" };

    case RECORDING: {
        const seconds = status.imu_samples / (app.imuHz || 941);
        const bench = status.trig_source === SOURCE_PC;
        const megabytes = (status.pages_written * PAGE_SIZE / 1048576).toFixed(1) + " MB";
        if (bench) {
            return { tone: "rec", title: "Recording", pct: Math.min(100, seconds / 1.2),
                sub: Math.floor(seconds) + " of 120 s \u00B7 " + megabytes };
        }
        return { tone: "rec", title: "Recording", pct: undefined,
            sub: Math.floor(seconds) + " s \u00B7 " + megabytes };
    }

    case FINISHING:
        return { tone: "rec", title: "Finishing", sub: "writing the last pages" };
    }

    const flash = app.flash;
    if (!flash) {
        return { tone: "ok", title: "Connected", sub: "reading the flash" + next };
    }
    if (!flash.slots.some(Boolean)) {
        return { tone: "ok", title: "Ready", sub: "flash is empty" + next };
    }
    const subs = {
        none: "not exported yet",
        problems: "downloaded; the recording has problems (see the summary)",
        earlier: "downloaded in an earlier session: check the .zip is in your files",
        now: "downloaded: check the .zip is in your files",
    };
    if (exported === "none") {
        return { tone: "warn", title: "Recording saved", sub: subs[exported] + next, subTone: "warn" };
    }
    return { tone: "ok", title: "Recording saved", sub: subs[exported] + next, subTone: "" };
}

// What is known about exporting what's on the flash:
//   "none"      a recording not downloaded
//   "problems"  downloaded, and the decoder found problems
//   "earlier"   downloaded, but in an earlier session, so the file may be gone
//   "now"       downloaded in this session
//   ""          nothing to export
// Only a download started in this session counts as safe to erase.
function exportState() {
    const flash = app.flash;
    const exports = [];
    if (flash) {
        flash.slots.forEach((used, k) => {
            if (used) {
                exports.push(app.exported.get(recordingKey(k)));
            }
        });
    }
    if (!exports.length) {
        return "";
    }
    if (exports.some(x => !x)) {
        return "none";
    }
    if (exports.some(x => !x.ok)) {
        return "problems";
    }
    if (exports.some(x => !x.now)) {
        return "earlier";
    }
    return "now";
}

// The mounting in words, with where it is kept underneath
function mountingRow(axes) {
    const source = mountSource();
    let shown;
    let detail;
    if (source === "default") {
        shown = "<span class='warn'>Not set</span>";
        detail = "assuming the sled until Axis setup";
    } else {
        let where = "saved in this browser";
        if (source === "board") {
            where = "saved on the board";
        }
        shown = noseWords(axes[2]);
        detail = "nose = chip " + withMinusSign(axes[2]) + " · " + where;
    }
    return "<div class='row' title='rocket x, y, z = chip " + axes.join(", ") + "'><span>Mounting</span><span>"
        + shown + "<small>" + detail + "</small></span></div>";
}

// Firmware v6: the flight logic and the Kalman filter run in shadow mode. They log what they would
// do, and nothing fires.
const LOGIC_STATES = ["Not ready", "Ready", "Boost", "Coast", "Descent", "Landed", "Gave up"];
const LOGIC_NOT_READY = 0;
const LOGIC_GAVE_UP = 6;

function logicRow(status) {
    const logicState = status.fl_state;
    // centimetres to metres with one decimal. "|| 0" avoids "-0.0".
    function metres(cm) {
        return (Math.round(cm / 10) / 10 || 0).toFixed(1);
    }
    let sub;
    if (logicState === LOGIC_NOT_READY) {
        sub = "stand it nose-up and still for 2 s";
    } else if (logicState === LOGIC_GAVE_UP) {
        sub = "until the next power-up";
    } else {
        let sign = "";
        if (Math.round(status.kf_v_cms / 10) >= 0) {
            sign = "+";
        }
        sub = "Kalman " + metres(status.kf_h_cm) + " m, " + sign + metres(status.kf_v_cms) + " m/s";
    }
    let tone = "";
    if (logicState === LOGIC_GAVE_UP) {
        tone = "warn";
    } else if (logicState >= 1) {
        tone = "ok";
    }
    return "<div class='row'><span>Flight logic</span><span class='" + tone + "'>"
        + escapeHtml(LOGIC_STATES[logicState] || "?") + "<small>" + escapeHtml(sub) + "</small></span></div>";
}

function plural(count, word) {
    if (count > 1) {
        return count + " " + word + "s";
    }
    return count + " " + word;
}

function boardSection(status) {
    const issues = [];
    if (app.flash) {
        if (app.flash.id !== FLASH_CHIP_ID) {
            issues.push("flash chip not recognised (ID " + app.flash.id.toString(16) + ")");
        }
        if (app.flash.sr & 0x427D) {
            issues.push("flash is write-protected");
        }
    }
    if (firmwareAtLeast(4)) {
        if ((status.reset_flags >>> 29) & 1) {
            issues.push("restarted by the watchdog");
        }
        if (status.spi_timeouts) {
            issues.push(status.spi_timeouts + " flash bus timeouts");
        }
        if (status.adc_timeouts) {
            issues.push(status.adc_timeouts + " voltage-reading timeouts");
        }
        if (status.false_starts) {
            issues.push(plural(status.false_starts, "false start") + " erased");
        }
        if (status.baro_bad) {
            issues.push(plural(status.baro_bad, "barometer reading") + " rejected");
        }
    }
    let html;
    if (issues.length) {
        html = row("Health", issues.join("; "), "warn");
    } else {
        html = row("Health", "OK", "ok");
    }
    html += mountingRow(mountingAxes());
    if (firmwareAtLeast(6)) {
        html += logicRow(status);
    }

    const testBuild = status.build_flags & BUILD_TEST;
    if (status.fw_size) {
        let firmware = "v" + status.fw_version;
        if (testBuild) {
            firmware += " TEST BUILD";
        }
        firmware += " <span class='mono muted'>" + hex8(status.fw_crc) + "</span>";
        let tone = "";
        if (testBuild) {
            tone = "warn";
        }
        html += row("Firmware", firmware, tone);
    } else {
        html += row("Firmware", "old build", "warn");
    }

    let link = "";
    if (app.link) {
        link = escapeHtml(app.link.version) + ", ";
    }
    if (app.khz >= 1000) {
        link += app.khz / 1000 + " MHz";
    } else {
        link += app.khz + " kHz";
    }
    return html + row("Link", link);
}

function recordingSection(status) {
    const flash = app.flash;
    const total = layout()[0] * layout()[1];
    if (flash.slots.length !== 1 || !firmwareAtLeast(4)) {
        // Firmware v3: two slots, used or not
        return flash.slots.map((used, k) => {
            const label = "Slot " + (k + 1);
            if (!used) {
                return row(label, "empty", "muted");
            }
            // Downloaded, in this session or an earlier one
            if (app.exported.has(recordingKey(k))) {
                return row(label, "saved, exported", "ok");
            }
            return row(label, "saved, not exported", "warn");
        }).join("");
    }

    const recording = flash.rec;
    if (!flash.slots[0]) {
        return "";
    }
    if (!recording || recording.unreadable) {
        return row("Contents", "not a TinyFC recording", "warn");
    }
    let html = row("Flight", "#" + recording.flight);
    let startedBy = SOURCES[recording.source] || "source " + recording.source;
    if (recording.resumed) {
        html += row("Started by", startedBy + ", resumed after a reset", "warn");
    } else {
        html += row("Started by", startedBy, "");
    }
    const bench = recording.source === SOURCE_PC;
    if (recording.seconds !== undefined) {
        let fromWhere = " from the trigger";
        if (bench) {
            fromWhere = "";
        }
        html += row("Length", recording.seconds.toFixed(1) + " s" + fromWhere);
    }

    let ended;
    if (!recording.ended) {
        ended = "didn't finish (power lost?)";
    } else if (recording.full) {
        ended = "flash full";
    } else if (status.recordings && status.stop_reason) {
        ended = STOP_REASONS[status.stop_reason] || "code " + status.stop_reason;
    } else if (bench) {
        ended = "timer (bench)";
    } else {
        ended = "finished normally";
    }
    if (recording.ended) {
        html += row("Ended", ended, "");
    } else {
        html += row("Ended", ended, "warn");
    }

    if (recording.peakG !== undefined) {
        if (recording.peakG >= 31.5) {
            html += row("Peak", "32 g or more (sensor limit)");
        } else {
            html += row("Peak", recording.peakG.toFixed(1) + " g on one axis");
        }
    }
    if (!bench) {
        html += row("Battery at launch", voltsText(recording.battMv));
    }
    if (recording.dropped) {
        html += row("Dropped pages", recording.dropped, "warn");
    }
    return html + usageBar(recording.pages * PAGE_SIZE, total);
}

// How much of the flash is used, as a thin bar
function usageBar(bytes, total) {
    const percent = 100 * bytes / total;
    return "<div class='fill'><div><i style='width:" + percent.toFixed(1) + "%'></i></div><span>"
        + (bytes / 1048576).toFixed(2) + " of " + (total / 1048576).toFixed(1) + " MB</span></div>";
}

const STATE_CLASS = { [ARMED]: "wait", [RECORDING]: "rec", [FINISHING]: "rec", [BENCH]: "ok", [FAULT]: "bad" };

function render() {
    const status = app.status;
    const linked = !!app.link;

    // The overlay: the name, the state and the ID
    if (!linked) {
        byId("name").textContent = "TinyFC Mission Control";
    } else if (!app.uid) {
        byId("name").textContent = "No board found";
    } else {
        byId("name").textContent = boardName() || "Unnamed board";
    }
    // The line under the name stays empty until a board answers.
    if (app.uid) {
        byId("uid").textContent = "ID " + app.uid;
    } else {
        byId("uid").textContent = "";
    }
    byId("state").hidden = !status;
    if (status) {
        byId("state").textContent = STATE_LABELS[status.state] || status.state;
        byId("state").className = STATE_CLASS[status.state] || "";
    }
    setText(byId("err"), app.error || "");

    // The side panel: the status block, the recording on the flash, and the board
    const top = hero(status);
    if (byId("heroText").textContent !== top.title) {
        // A new state: fade it in.
        byId("hero").classList.remove("changed");
        void byId("hero").offsetWidth;
        byId("hero").classList.add("changed");
    }
    byId("hero").dataset.tone = top.tone;
    setText(byId("heroText"), top.title);
    setRing(byId("heroDot"), top.pct);

    // Phone, Live tab: the same, as a small pill over the 3D view while a job or a recording runs
    const pill = (top.tone === "busy" || top.tone === "rec") && !!app.link;
    byId("pill").hidden = !pill;
    if (pill) {
        let percent = top.pct;
        if (percent === undefined) {
            percent = 100;
        }
        setRing(byId("pill").firstChild, percent);
        let text = top.title;
        if (top.sub) {
            text += " \u00B7 " + top.sub;
        }
        byId("pillText").textContent = text;
    }
    byId("badgeRec").hidden = top.subTone !== "warn";
    setText(byId("heroSub"), top.sub || "");
    byId("heroSub").className = top.subTone || "";
    byId("heroBar").hidden = top.pct === undefined;
    if (top.pct !== undefined) {
        byId("heroBar").firstChild.style.width = top.pct + "%";
    }

    if (status) {
        byId("status").innerHTML = boardSection(status);
    } else {
        byId("status").innerHTML = "";
    }
    byId("boardBox").hidden = !status;
    let recordingHtml = "";
    if (status && app.flash && ![RECORDING, FINISHING].includes(status.state)) {
        recordingHtml = recordingSection(status);
    }
    let summaryHtml = "";
    if (recordingHtml) {
        summaryHtml = summarySection();
    }
    byId("summaries").innerHTML = summaryHtml;
    byId("sumBox").hidden = !summaryHtml;
    byId("flash").innerHTML = recordingHtml;
    byId("flashBox").hidden = !recordingHtml;
    renderLive();

    // The controls
    const ready = !!(status && MAILBOX_STATES.includes(status.state) && !app.busy && !app.queued
        && !app.confirm && !app.renaming);
    const bench = ready && status.state === BENCH;
    const hasBlankSlot = !!(app.flash && app.flash.slots.length && app.flash.slots.some(used => !used));
    // Connect and Disconnect share one place in the bar. Export is beside them, greyed out until a
    // board answers.
    byId("connect").hidden = linked;
    byId("disconnect").hidden = !linked;
    byId("export").disabled = !ready;
    byId("erase").disabled = !bench;
    // With fault 3 the board refuses.
    byId("record").disabled = !(bench && hasBlankSlot && status.fault !== FAULT_FLASH_CHIP);
    if (firmwareAtLeast(5)) {
        byId("axesBtn").disabled = !bench;
    } else {
        byId("axesBtn").disabled = !(ready && [ARMED, DONE, BENCH].includes(status.state));
    }
    byId("zero").disabled = !(status && LIVE_STATES.includes(status.state));
    byId("rename").disabled = !(bench && firmwareAtLeast(4));
    if (firmwareAtLeast(4)) {
        byId("rename").title = "Name this board (kept on the board)";
    } else {
        byId("rename").title = "needs firmware v4";
    }
    byId("renameForm").hidden = !app.renaming;
    byId("disconnect").disabled = !!(app.busy || app.wantDisconnect);
    if (app.wantDisconnect) {
        byId("disconnect").lastChild.textContent = "Disconnecting...";
    } else {
        byId("disconnect").lastChild.textContent = "Disconnect";
    }
    byId("confirm").hidden = !app.confirm;
    if (app.confirm) {
        byId("confirmText").innerHTML = app.confirm.text;
    }
}

// ---------------- the buttons

function isStLink(device) {
    return StLink.FILTERS.some(filter => filter.productId === device.productId);
}

byId("connect").onclick = async () => {
    if (!navigator.usb) {
        report("this browser has no WebUSB: use Chrome", "bad");
        return;
    }
    try {
        // An ST-Link allowed before is used again without the picker, for example after Disconnect.
        const known = (await navigator.usb.getDevices()).find(isStLink);
        if (known) {
            await useDevice(known);
        } else {
            await useDevice(await navigator.usb.requestDevice({ filters: StLink.FILTERS }));
        }
    } catch (e) {
        // NotFoundError: the picker was closed with nothing chosen.
        if (e.name !== "NotFoundError") {
            report(e.message, "bad");
        }
    }
};

// Disconnect appears where Connect was, so the second click of a double-click on Connect lands on
// it. Ignore clicks in its first second.
const DISCONNECT_GUARD_MS = 1000;

byId("disconnect").onclick = () => {
    if (Date.now() - app.connectedAt < DISCONNECT_GUARD_MS) {
        return;
    }
    if (app.link) {
        app.wantDisconnect = true;
        jobs = [];
        app.confirm = null;
        render();
    }
};

function queue(name, job) {
    if (app.queued || app.busy) {
        return;
    }
    app.queued = name;
    jobs.push([name, job]);
    buzz(10);
    render();
}

byId("export").onclick = () => {
    queue("export", doExport);
};

byId("record").onclick = () => {
    const uid = app.uid;
    queue("record", () => doTrigger(uid));
};

byId("axesBtn").onclick = () => {
    const uid = app.uid;
    queue("axis setup", () => doAxes(uid));
};

byId("zero").onclick = () => {
    app.zeroAltitude = null;
    renderLive();
};

byId("resetHeading").onclick = () => {
    if (!attitude.ready) {
        return;
    }
    attitude.resetHeading(...headingAxes());
    if (view) {
        view.setAttitude(attitude.q);
    }
    renderLive();
};

function setView(mode) {
    if (view) {
        view.setMode(mode);
    }
    byId("vRocket").classList.toggle("on", mode === "rocket");
    byId("vBoard").classList.toggle("on", mode === "board");
}

byId("vRocket").onclick = () => {
    setView("rocket");
};

byId("vBoard").onclick = () => {
    setView("board");
};

byId("theme").onclick = () => {
    let theme = "dark";
    if (document.documentElement.dataset.theme === "dark") {
        theme = "light";
    }
    document.documentElement.dataset.theme = theme;
    localStorage.setItem("tinyfc-theme", theme);
    if (view) {
        view.setTheme(theme);
    }
};

byId("rename").onclick = () => {
    app.renaming = { uid: app.uid };
    byId("renameInput").value = boardName() || "";
    render();
    byId("renameInput").focus();
};

byId("renameCancel").onclick = () => {
    app.renaming = null;
    render();
};

byId("renameGo").onclick = () => {
    const name = byId("renameInput").value.trim();
    if (!/^[ -~]{1,16}$/.test(name)) {
        report("names are 1 to 16 plain characters (letters, digits, spaces, punctuation)", "warn");
        return;
    }
    if (!app.renaming) {
        return;
    }
    const uid = app.renaming.uid;    // the board the form was opened for
    app.renaming = null;
    queue("rename", () => doRename(uid, name));
};

byId("renameInput").onkeydown = e => {
    if (e.key === "Enter") {
        byId("renameGo").click();
    }
    if (e.key === "Escape") {
        byId("renameCancel").click();
    }
};

byId("erase").onclick = () => {
    let slots = [];
    if (app.flash) {
        slots = app.flash.slots;
    }
    function which(numbers) {
        if (slots.length === 1) {
            return "The recording";
        }
        return "Slot " + numbers.join(" and ");
    }
    // The slots not exported, and those exported only in an earlier session, numbered from 1
    const unsaved = [];
    const earlier = [];
    slots.forEach((used, k) => {
        if (!used) {
            return;
        }
        const exported = app.exported.get(recordingKey(k));
        if (!exported) {
            unsaved.push(k + 1);
        } else if (!exported.now) {
            earlier.push(k + 1);
        }
    });
    let warning;
    if (unsaved.length) {
        warning = "<span class='bad'>" + which(unsaved) + " hasn't been exported.</span>";
    } else if (earlier.length) {
        warning = "<span class='bad'>" + which(earlier)
            + " was downloaded in an earlier session: check the .zip is still in your files.</span>";
    } else {
        warning = "Check the exported .zip is in your Downloads first.";
    }
    // The flash as shown now. doErase checks it is still the same before it erases.
    app.confirm = {
        uid: app.uid,
        signature: flashSignature(),
        text: "Everything on " + escapeHtml(boardName() || "this board") + "'s flash will be gone. "
            + warning + " Type ERASE to go ahead.",
    };
    byId("confirmInput").value = "";
    render();
    byId("confirmInput").focus();
};

byId("confirmGo").onclick = () => {
    if (!app.confirm) {
        return;
    }
    if (byId("confirmInput").value.trim() !== "ERASE") {
        report("erase not started: type ERASE exactly", "warn");
        return;
    }
    const confirmation = app.confirm;
    app.confirm = null;
    queue("erase", () => doErase(confirmation));
};

byId("confirmCancel").onclick = () => {
    app.confirm = null;
    report("erase cancelled");
    render();
};

byId("confirmInput").onkeydown = e => {
    if (e.key === "Enter") {
        byId("confirmGo").click();
    }
    if (e.key === "Escape") {
        byId("confirmCancel").click();
    }
};

// ---------------- how the app feels

// A short vibration. Android only. Elsewhere nothing happens.
function buzz(pattern) {
    try {
        if (navigator.vibrate) {
            navigator.vibrate(pattern);
        }
    } catch (_) {
        // Not allowed here. Nothing to do.
    }
}

// A progress ring in place of a dot. percent undefined: back to the dot.
function setRing(element, percent) {
    if (percent === undefined) {
        if (element.classList.contains("ring") && element.id === "heroDot") {
            element.classList.remove("ring");
            element.innerHTML = "";
        }
        return;
    }
    if (!element.querySelector("svg")) {
        element.innerHTML = "<svg viewBox='0 0 20 20'><circle class='track' cx='10' cy='10' r='8'/>"
            + "<circle class='done' cx='10' cy='10' r='8'/></svg>";
    }
    element.classList.add("ring");
    const circumference = 2 * Math.PI * 8;
    const done = element.querySelector(".done");
    done.style.strokeDasharray = circumference;
    done.style.strokeDashoffset = circumference * (1 - Math.max(0, Math.min(100, percent)) / 100);
}

// The phone's tabs
function setTab(tab) {
    byId("app").dataset.tab = tab;
    for (const button of document.querySelectorAll("#tabs button")) {
        button.classList.toggle("on", button.dataset.tab === tab);
    }
    if (tab === "board") {
        byId("badgeLog").hidden = true;
    }
    byId("side").scrollTop = 0;
    setMore(false);
}

for (const button of document.querySelectorAll("#tabs button")) {
    button.onclick = () => {
        if (byId("app").dataset.tab !== button.dataset.tab) {
            buzz(6);
            setTab(button.dataset.tab);
        }
    };
}

// A long press on the 3D view shouldn't bring up the browser's menu.
byId("c3d").addEventListener("contextmenu", e => e.preventDefault());

// The phone's More sheet. It closes after any action in it, on a tap outside it, or with Escape.
function setMore(open) {
    byId("controls").classList.toggle("open", open);
    byId("moreBtn").setAttribute("aria-expanded", open);
}

byId("moreBtn").onclick = e => {
    e.stopPropagation();
    setMore(!byId("controls").classList.contains("open"));
};

byId("more").addEventListener("click", e => {
    if (e.target.closest("button")) {
        setMore(false);
    }
});

document.addEventListener("click", e => {
    if (!e.target.closest("#more")) {
        setMore(false);
    }
});

document.addEventListener("keydown", e => {
    if (e.key === "Escape") {
        setMore(false);
    }
});

byId("logMore").onclick = () => {
    const all = byId("log").classList.toggle("all");
    if (all) {
        byId("logMore").textContent = "Show fewer";
    } else {
        byId("logMore").textContent = "Show all " + byId("log").childNodes.length;
    }
};

// ---------------- start

if (view) {
    view.setTheme(document.documentElement.dataset.theme);
}

if (!navigator.usb) {
    report("This browser has no WebUSB. Use Chrome on Android or a desktop.", "bad");
} else {
    navigator.usb.addEventListener("connect", e => {
        if (isStLink(e.device)) {
            useDevice(e.device);
        }
    });
    navigator.usb.addEventListener("disconnect", e => {
        if (app.link && e.device === app.link.device) {
            dropDevice();
        }
    });
    // An ST-Link allowed before is opened at once, with no picker.
    navigator.usb.getDevices().then(devices => {
        const known = devices.find(isStLink);
        if (known) {
            useDevice(known);
        }
    });
}

if ("serviceWorker" in navigator) {
    navigator.serviceWorker.register("sw.js").catch(() => {});
}
render();
