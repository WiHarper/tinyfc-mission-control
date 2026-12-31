# TinyFC Mission Control

The ground station for the [TinyFC](https://github.com/WiHarper/tinyfc-firmware) flight logger. It runs in Chrome
and talks to the board through an ST-Link over WebUSB, using the SWD wires the board is programmed through. There's
no USB port on TinyFC, and nothing to install on the computer or phone.

It shows the board's state, its live readings and its attitude in 3D (as the rocket, or as the board), and it
exports the recording, erases the flash, starts 120 s bench recordings, sets which way the board is mounted in the
rocket and names the board. Export reads the recording, checking every block with a CRC-32, and saves one `.zip`:
the raw `.bin`, a short summary, CSV files, and a flight folder for Burnout. The summary also shows on the page.

A browser never says whether a download was saved, so after an export the page says "downloaded: check the .zip is
in your files", not "saved". A download from an earlier session keeps a red line in the Erase dialog. Erase reads the
flash again just before it erases, and cancels if the recording changed since the dialog opened.

It works on Android (Chrome, ST-Link on a USB OTG adapter) as well as a desktop, and it can be installed as an app,
after which it works offline.

## Layout

- `public/` is the whole site, served as it is. No build step.
  - `stlink.js`: the ST-Link USB protocol (connect, SWD reads and writes).
  - `app.js`: the board: status block, mailbox commands, export, erase, the page.
  - `decode.js`: the log format, the same decoder as `decode_log.py` in the firmware repo.
  - `attitude.js`: attitude from the live accelerometer and gyro readings (a complementary filter).
  - `view3d.js`: the 3D view (three.js).
  - `zip.js`: builds the export `.zip` (the browser's own deflate).
  - `sw.js`: the service worker: keeps a copy of the site so it opens with no signal.
  - `theme.js`: applies the saved light or dark theme before the page draws (no flash of the wrong one).
  - `vendor/`: three.js r187 with OrbitControls, Geist Mono and Roboto, copied from Burnout.
- `dev/`: a simulated board for testing without hardware.

## Deploying (Cloudflare Pages)

Connect this repository in Cloudflare Pages with:

- Build command: none
- Build output directory: `public`

`public/_headers` sets the security headers, allows WebUSB for the page itself, and keeps `sw.js` uncached so
installed copies pick up new versions.

## Testing without a board

```
py dev/serve.py
```

then open http://127.0.0.1:8765/ and, in the browser console, run `useDevice({productId: 0x374b})`. That connects to
a simulated TinyFC on firmware v7 that rocks slowly back and forth, so the 3D view moves. Every 7th block it sends is
corrupted on purpose, to exercise the retries. To have something to export, save a real recording as
`dev/sample.bin` (it's ignored by git).

## Attitude

The firmware smooths its live readings over about 70 ms and the page reads them about 20 times a second, so the 3D
view runs roughly 0.1 s behind the board.

Tilt is corrected by the accelerometer whenever the board is close to 1 g, so it doesn't drift. Rotation about the
vertical has nothing to correct it (there's no compass), so the roll angle slowly drifts; **Reset roll** sets it back
to 0. While the board is still, the page measures the gyro's offset and subtracts it, which slows that drift down.
