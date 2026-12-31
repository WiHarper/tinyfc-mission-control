// attitude.js: which way the board points, from the logger's live readings.
// It adds up the gyro's turns, and corrects them toward the accelerometer's "up" while the board is
// nearly still. This is a Mahony complementary filter.
// It works in the chip's own axes. app.js turns the result into rocket axes with the mounting from
// Axis setup. Nothing corrects the heading (the turn about the vertical), because there is no
// compass, so the heading drifts slowly. resetHeading() sets it back.
// q is the rotation from chip axes to the world (x and y level, z up), as [w, x, y, z].
"use strict";
(function (root) {
    const DEGREES_TO_RADIANS = Math.PI / 180;

    // v scaled to length 1. A zero vector stays zero.
    function unit(v) {
        const length = Math.hypot(v[0], v[1], v[2]) || 1;
        return [v[0] / length, v[1] / length, v[2] / length];
    }

    function cross(a, b) {
        return [
            a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0],
        ];
    }

    // The quaternion product a b
    function multiply(a, b) {
        return [
            a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
            a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
            a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
            a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0],
        ];
    }

    // q scaled to length 1
    function normalize(q) {
        const length = Math.hypot(q[0], q[1], q[2], q[3]) || 1;
        return q.map(x => x / length);
    }

    // Rotate the vector v by q (body to world).
    function rotate(q, v) {
        const conjugate = [q[0], -q[1], -q[2], -q[3]];
        const p = multiply(multiply(q, [0, v[0], v[1], v[2]]), conjugate);
        return [p[1], p[2], p[3]];
    }

    // The shortest rotation that takes the unit vector a onto the unit vector b
    function between(a, b) {
        const c = cross(a, b);
        const dot = a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
        if (dot < -0.9999) {
            // Opposite directions: turn half a circle about any axis at right angles to a.
            let axis;
            if (Math.abs(a[0]) < 0.9) {
                axis = unit(cross(a, [1, 0, 0]));
            } else {
                axis = unit(cross(a, [0, 1, 0]));
            }
            return [0, axis[0], axis[1], axis[2]];
        }
        return normalize([1 + dot, c[0], c[1], c[2]]);
    }

    class Attitude {
        constructor() {
            this.reset();
        }

        reset() {
            this.q = [1, 0, 0, 0];
            this.bias = [0, 0, 0];
            this.ready = false;
            this.still = false;
        }

        // acc in mg and gyro in mdps, in chip axes: the firmware's live values, smoothed over about
        // 70 ms. dt in s.
        update(acc, gyro, dt) {
            const g = acc.map(v => v / 1000);
            const magnitude = Math.hypot(g[0], g[1], g[2]);
            const degPerS = gyro.map(v => v / 1000);
            // Written this way so a NaN reading returns too.
            if (!(magnitude > 0.2)) {
                return;
            }
            // At rest the accelerometer reads "up".
            const up = unit(g);
            if (!this.ready) {
                this.q = between(up, [0, 0, 1]);
                this.ready = true;
                return;
            }
            dt = Math.min(Math.max(dt, 0), 0.25);

            // Still: about 1 g and hardly turning. Then the gyro reading is its offset, and the
            // accelerometer's "up" can be trusted. The filter learns the offset over about 4 s.
            // Orion's offset was up to 0.34 deg/s.
            const turning = Math.hypot(degPerS[0] - this.bias[0], degPerS[1] - this.bias[1],
                degPerS[2] - this.bias[2]);
            this.still = Math.abs(magnitude - 1) < 0.06 && turning < 6;
            if (this.still) {
                const k = Math.min(1, dt / 4);
                for (let i = 0; i < 3; i++) {
                    this.bias[i] += (degPerS[i] - this.bias[i]) * k;
                }
            }
            const radPerS = degPerS.map((v, i) => (v - this.bias[i]) * DEGREES_TO_RADIANS);

            // Correct toward the measured "up": strongly when still, less when moving, and not at
            // all in free fall or a hard push.
            let gain = 0;
            if (Math.abs(magnitude - 1) < 0.15) {
                if (this.still) {
                    gain = 2.0;
                } else {
                    gain = 0.6;
                }
            }
            if (gain) {
                // The world's "up", seen from the chip
                const predicted = rotate([this.q[0], -this.q[1], -this.q[2], -this.q[3]], [0, 0, 1]);
                const error = cross(up, predicted);
                for (let i = 0; i < 3; i++) {
                    radPerS[i] += gain * error[i];
                }
            }

            const change = multiply(this.q, [0, radPerS[0], radPerS[1], radPerS[2]]);
            this.q = normalize(this.q.map((v, i) => v + 0.5 * dt * change[i]));
        }

        // Turn about the vertical so that `axis` (chip axes) points along the world's +x. If `axis`
        // is vertical, use `side` instead. The view then starts from the same heading every time.
        resetHeading(axis, side) {
            let v = rotate(this.q, axis);
            if (Math.hypot(v[0], v[1]) < 0.3) {
                v = rotate(this.q, side);
            }
            const yaw = Math.atan2(v[1], v[0]);
            this.q = normalize(multiply([Math.cos(-yaw / 2), 0, 0, Math.sin(-yaw / 2)], this.q));
        }

        // The tilt from vertical of `nose` (chip axes), in degrees. And the roll about it: the
        // direction `side` points, seen from above, -180 to 180 degrees.
        angles(nose, side) {
            const n = rotate(this.q, nose);
            const s = rotate(this.q, side);
            const tilt = Math.acos(Math.max(-1, Math.min(1, n[2]))) / DEGREES_TO_RADIANS;
            const roll = Math.atan2(s[1], s[0]) / DEGREES_TO_RADIANS;
            return { tilt: tilt, roll: roll };
        }
    }

    Attitude.rot = rotate;
    const api = { Attitude };
    if (typeof module !== "undefined") {
        module.exports = api;
    } else {
        root.TinyAttitude = api;
    }
})(this);
