// stlink.js: the ST-Link's USB protocol, over WebUSB. It connects over SWD without resetting the
// board, and reads and writes the board's memory. It uses the commands that the open-source stlink,
// OpenOCD and pyOCD projects use, for the ST-Link V2, V2-1 and V3.
// app.js uses it. It knows nothing about TinyFC.
"use strict";
(function (root) {
    const STATUS_OK = 0x80;

    // SWD WAIT (from the AP or the DP): the board's bus is busy, so try again. When the board saves
    // its name or mounting, its flash erase (about 22 ms) stalls the core and holds the bus. A read
    // then gets WAIT for a moment. WAIT_TRIES tries, WAIT_MS apart, cover that. Any other status
    // fails at once.
    const STATUS_WAIT = [0x10, 0x14];
    const WAIT_TRIES = 60;
    const WAIT_MS = 5;

    // USB product ID: the name, the command endpoints, and whether it is a V3
    const PROBES = {
        0x3748: { name: "ST-Link V2",   out: 2, in: 1, v3: false },
        0x374B: { name: "ST-Link V2-1", out: 1, in: 1, v3: false },
        0x3752: { name: "ST-Link V2-1", out: 1, in: 1, v3: false },
        0x374E: { name: "ST-Link V3",   out: 1, in: 1, v3: true },
        0x374F: { name: "ST-Link V3",   out: 1, in: 1, v3: true },
        0x3753: { name: "ST-Link V3",   out: 1, in: 1, v3: true },
        0x3754: { name: "ST-Link V3",   out: 1, in: 1, v3: true },
    };
    const FILTERS = Object.keys(PROBES).map(id => ({ vendorId: 0x0483, productId: Number(id) }));

    // SWD clock in kHz: the V2's clock divider
    const CLOCK_DIVIDERS = {
        4000: 0, 1800: 1, 950: 3, 480: 7, 240: 15, 125: 31, 100: 40, 50: 79, 25: 158, 15: 265, 5: 798,
    };

    function sleep(ms) {
        return new Promise(resolve => setTimeout(resolve, ms));
    }

    // A number as 8 hex digits
    function hex8(n) {
        return (n >>> 0).toString(16).toUpperCase().padStart(8, "0");
    }

    // A 32-bit number as 4 little-endian bytes
    function le32(n) {
        return [n & 255, (n >>> 8) & 255, (n >>> 16) & 255, (n >>> 24) & 255];
    }

    // 4 little-endian bytes from bytes[i] as an unsigned 32-bit number
    function u32(bytes, i) {
        return (bytes[i] | (bytes[i + 1] << 8) | (bytes[i + 2] << 16) | (bytes[i + 3] << 24)) >>> 0;
    }

    class StLink {
        constructor(device) {
            this.device = device;
            this.probe = PROBES[device.productId];
            if (this.probe) {
                this.name = this.probe.name;
            } else {
                this.name = "unknown ST-Link";
            }
            this.swd = false;    // in an SWD session with a board
        }

        // Send a 16-byte command, then outData if there is any, then read inLength bytes back.
        async _transfer(command, inLength, outData) {
            const block = new Uint8Array(16);
            block.set(command);
            const sent = await this.device.transferOut(this.probe.out, block);
            if (sent.status !== "ok") {
                throw new Error("USB write failed (" + sent.status + ")");
            }
            if (outData) {
                const sentData = await this.device.transferOut(this.probe.out, outData);
                if (sentData.status !== "ok") {
                    throw new Error("USB write failed (" + sentData.status + ")");
                }
            }
            if (!inLength) {
                return null;
            }
            const answer = await this.device.transferIn(this.probe.in, inLength);
            if (answer.status !== "ok") {
                throw new Error("USB read failed (" + answer.status + ")");
            }
            const data = answer.data;
            return new Uint8Array(data.buffer.slice(data.byteOffset, data.byteOffset + data.byteLength));
        }

        async open() {
            if (!this.probe) {
                throw new Error("not a supported ST-Link");
            }
            const device = this.device;
            if (!device.opened) {
                await device.open();
            }
            if (device.configuration === null) {
                await device.selectConfiguration(1);
            }
            // The debug interface is the vendor-specific one. The others are mass storage and the
            // serial port.
            const debug = device.configuration.interfaces.find(
                candidate => candidate.alternates[0].interfaceClass === 0xFF);
            if (!debug) {
                throw new Error("no debug interface on this ST-Link");
            }
            await device.claimInterface(debug.interfaceNumber);

            const version = await this._transfer([0xF1], 6);    // GET_VERSION
            if (this.probe.v3) {
                this.version = this.name;
            } else {
                const jtagVersion = (((version[0] << 8) | version[1]) >> 6) & 0x3F;
                this.version = this.name + " J" + jtagVersion;
            }
        }

        async targetVolts() {
            const answer = await this._transfer([0xF7], 8);    // GET_TARGET_VOLTAGE
            const reference = u32(answer, 0);
            const target = u32(answer, 4);
            if (!reference) {
                return 0;
            }
            return 2 * target * 1.2 / reference;
        }

        // Start an SWD session without resetting the board, so it keeps running.
        async connect(khz) {
            const mode = (await this._transfer([0xF5], 2))[0];    // GET_CURRENT_MODE
            if (mode === 0x00) {
                await this._transfer([0xF3, 0x07], 0);            // leave DFU mode
            }
            if (mode === 0x02) {
                await this._transfer([0xF2, 0x21], 0);            // close a debug session left open
            }
            this.swd = false;

            if (!this.probe.v3) {
                // The SWD clock. Old ST-Link firmware ignores it.
                const divider = CLOCK_DIVIDERS[khz];
                await this._transfer([0xF2, 0x43, divider & 255, divider >> 8], 2);
            }

            const entered = await this._transfer([0xF2, 0x30, 0xA3], 2);    // enter SWD, no reset
            if (entered[0] !== STATUS_OK) {
                throw new Error("no board answering over SWD (status 0x" + entered[0].toString(16) + ")");
            }
            const ids = await this._transfer([0xF2, 0x31], 12);              // READ_IDCODES
            if (ids[0] !== STATUS_OK) {
                throw new Error("no board answering over SWD");
            }
            this.swd = true;
            return u32(ids, 4);
        }

        // The last transfer's status. True: done. False: the board said WAIT, so do the same
        // transfer again. Any other status throws.
        async _status(what, address, tries) {
            const answer = await this._transfer([0xF2, 0x3B], 2);    // GETLASTRWSTATUS
            const status = answer[0];
            if (status === STATUS_OK) {
                return true;
            }
            const busy = STATUS_WAIT.includes(status);
            if (busy && tries < WAIT_TRIES) {
                await sleep(WAIT_MS);
                return false;
            }
            this.swd = false;
            let detail = "";
            if (busy) {
                detail = ": the board stayed busy";
            }
            throw new Error("SWD " + what + " at " + hex8(address) + " failed (status 0x"
                + status.toString(16) + detail + ")");
        }

        // Read `length` bytes. The address and length are multiples of 4. Each piece stays inside
        // one 1 KB block, as the ST-Link needs.
        async read(address, length) {
            if (!this.swd) {
                throw new Error("not connected");
            }
            const result = new Uint8Array(length);
            let done = 0;
            while (done < length) {
                const pieceAddress = address + done;
                const pieceLength = Math.min(length - done, 1024 - (pieceAddress & 1023));
                for (let tries = 0; ; tries++) {
                    const command = [0xF2, 0x07, ...le32(pieceAddress), pieceLength & 255, pieceLength >> 8];
                    await this._transfer(command, 0);    // READMEM_32BIT
                    const answer = await this.device.transferIn(this.probe.in, pieceLength);
                    if (answer.status !== "ok") {
                        throw new Error("USB read failed (" + answer.status + ")");
                    }
                    const ok = await this._status("read", pieceAddress, tries);
                    if (!ok) {
                        continue;    // WAIT: these bytes aren't valid, so read them again
                    }
                    const data = answer.data;
                    result.set(new Uint8Array(data.buffer, data.byteOffset, data.byteLength), done);
                    break;
                }
                done += pieceLength;
            }
            return result;
        }

        async write32(address, value) {
            if (!this.swd) {
                throw new Error("not connected");
            }
            for (let tries = 0; ; tries++) {
                const command = [0xF2, 0x08, ...le32(address), 4, 0];    // WRITEMEM_32BIT
                await this._transfer(command, 0, new Uint8Array(le32(value >>> 0)));
                const ok = await this._status("write", address, tries);
                if (ok) {
                    break;
                }
            }
        }

        async close() {
            try {
                if (this.swd) {
                    await this._transfer([0xF2, 0x21], 0);    // leave debug mode
                }
            } catch (_) {
                // The ST-Link may already be gone.
            }
            this.swd = false;
            try {
                await this.device.close();
            } catch (_) {
                // The same.
            }
        }
    }

    root.StLink = StLink;
    root.StLink.FILTERS = FILTERS;
    root.StLink.u32 = u32;
    root.StLink.hex8 = hex8;
})(this);
