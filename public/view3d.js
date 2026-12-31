// view3d.js: the 3D view. It draws the rocket or the TinyFC board, turned by the live attitude
// (attitude.js). It uses three.js from vendor/. app.js creates it and feeds it.
// The world is z-up, like the attitude. three.js is y-up, so everything sits in one group turned
// -90 degrees about x.
// Rocket: Cosmic Cargo's dimensions (424 mm long, 24.8 mm body, three trapezoid fins). It is drawn
// in rocket axes (nose +z) and turned into chip axes with the mounting from Axis setup.
// Board: TinyFC Rev 1 to scale (16.8 x 12.4 x 1.6 mm, parts at their KiCad positions), drawn 20
// times larger so it fills the view like the rocket.
// Chip axes on the board: +x points toward the J1/J3 header. (Measured: nose-up in the sled, header
// down, chip -x reads +1 g.) z points out of the IMU's package, which is on the bottom side, so z
// points out of the bottom face. y completes the right-handed set. The y and z signs follow from the
// IMU being on the bottom. They aren't checked against the datasheet's axis drawing yet. Lay the
// board top-up, and chip z should read -1 g.
"use strict";
(function (root) {
    const THREE = root.THREE;

    const COLORS = {
        dark:  { bg: 0x1c1c1d, grid: 0x3a3d42, grid2: 0x2a2d31, body: 0xe8e8e8, nose: 0xd23c3c, fin: 0xd23c3c, pcb: 0x1f5e3a },
        light: { bg: 0xf1f2f3, grid: 0xc4c8cd, grid2: 0xdde0e3, body: 0xfafafa, nose: 0xd23c3c, fin: 0xd23c3c, pcb: 0x1f6b3f },
    };
    const LID_COLOR = 0xbfc3c7;    // the BMP581's metal lid

    function rocket(colors) {
        // Cosmic Cargo, in metres
        const LENGTH = 0.424;
        const DIAMETER = 0.0248;
        const NOSE_LENGTH = 0.073;
        const FIN_ROOT = 0.070;
        const FIN_TIP = 0.035;
        const FIN_SPAN = 0.045;
        const FIN_SWEEP = 0.035;
        const FIN_THICKNESS = 0.002;

        const group = new THREE.Group();
        const bodyLength = LENGTH - NOSE_LENGTH;
        const body = new THREE.Mesh(
            new THREE.CylinderGeometry(DIAMETER / 2, DIAMETER / 2, bodyLength, 48),
            new THREE.MeshStandardMaterial({ color: colors.body, roughness: 0.45 }));
        body.rotation.x = Math.PI / 2;    // the cylinder lies along y. Turn it to lie along z.
        body.position.z = bodyLength / 2 - LENGTH / 2;
        group.add(body);

        // A nose close to an ogive, from a lathe profile
        const profile = [];
        for (let i = 0; i <= 24; i++) {
            const t = i / 24;
            const radius = (DIAMETER / 2) * Math.sqrt(1 - t * t) * (1 - 0.15 * t);
            profile.push(new THREE.Vector2(radius, t * NOSE_LENGTH));
        }
        const nose = new THREE.Mesh(new THREE.LatheGeometry(profile, 48),
            new THREE.MeshStandardMaterial({ color: colors.nose, roughness: 0.4 }));
        nose.rotation.x = Math.PI / 2;
        nose.position.z = LENGTH / 2 - NOSE_LENGTH;
        group.add(nose);

        // Three fins at the aft end: trapezoids in the rocket's x-z plane, swept back
        const shape = new THREE.Shape();
        shape.moveTo(0, 0);
        shape.lineTo(FIN_ROOT, 0);
        shape.lineTo(FIN_SWEEP + FIN_TIP, FIN_SPAN);
        shape.lineTo(FIN_SWEEP, FIN_SPAN);
        shape.lineTo(0, 0);
        const finGeometry = new THREE.ExtrudeGeometry(shape, { depth: FIN_THICKNESS, bevelEnabled: false });
        finGeometry.translate(0, 0, -FIN_THICKNESS / 2);
        const finMaterial = new THREE.MeshStandardMaterial({ color: colors.fin, roughness: 0.5 });
        for (let k = 0; k < 3; k++) {
            const holder = new THREE.Group();
            const fin = new THREE.Mesh(finGeometry, finMaterial);
            // The shape's x runs aft from the root's leading edge, its y outward, and its thickness
            // across. So shape x is rocket -z, shape y is rocket +x, and the thickness is rocket -y.
            // That is a proper rotation.
            fin.matrixAutoUpdate = false;
            fin.matrix.makeBasis(new THREE.Vector3(0, 0, -1), new THREE.Vector3(1, 0, 0),
                new THREE.Vector3(0, -1, 0));
            fin.matrix.setPosition(DIAMETER / 2, 0, -LENGTH / 2 + FIN_ROOT);
            holder.add(fin);
            holder.rotation.z = k * 2 * Math.PI / 3;
            group.add(holder);
        }
        group.userData.size = LENGTH;
        return group;
    }

    // TinyFC Rev 1: the outline and parts from tinyfc-hardware, in mm (KiCad positions). The board's
    // centre is at the origin.
    const BOARD = { width: 16.82, height: 12.35, thickness: 1.6, centreX: 144.29, centreY: -70.495 };
    // name, x, y (from the KiCad position file, with y up), rotation, side, width, depth, height, colour
    const PARTS = [
        ["U1", 142.8,   -68.745, 180, "B", 4.0, 4.0,  0.55, 0x1b1b1d],    // STM32C071, UFQFPN28
        ["U2", 144.75,  -73.415, 180, "B", 2.5, 3.0,  0.86, 0x2a2a2d],    // LSM6DSV32X, LGA-14 (the IMU)
        ["U3", 145.675, -69.15,  90,  "T", 2.0, 2.0,  0.8,  LID_COLOR],   // BMP581, metal lid
        ["U4", 139.984, -73.715, 90,  "B", 3.0, 2.0,  0.55, 0x1b1b1d],    // GD25Q32E, USON-8
        ["U5", 138.25,  -70.015, 180, "B", 2.0, 2.0,  0.75, 0x1b1b1d],    // NCP718, WDFN-6
        ["U6", 140.855, -72.92,  0,   "T", 6.0, 4.25, 4.25, 0xece4d2],    // JST GH 4-pin
        ["Q1", 137.625, -66.97,  270, "T", 1.0, 1.0,  0.4,  0x1b1b1d],
        ["D1", 146.31,  -66.46,  270, "T", 1.0, 0.5,  0.4,  0xf4f4f4],
        ["D2", 144.82,  -65.4,   180, "T", 1.0, 0.5,  0.4,  0xf4f4f4],
    ];

    function board(colors) {
        const SCALE = 0.001 * 20;    // mm to m, drawn 20 times larger
        const group = new THREE.Group();
        const pcb = new THREE.Mesh(
            new THREE.BoxGeometry(BOARD.width * SCALE, BOARD.height * SCALE, BOARD.thickness * SCALE),
            new THREE.MeshStandardMaterial({ color: colors.pcb, roughness: 0.6 }));
        group.add(pcb);

        for (const [, x, y, rotation, side, width, depth, height, color] of PARTS) {
            // A part turned by 90 or 270 degrees swaps its width and depth.
            let sizeX = width;
            let sizeY = depth;
            if (rotation % 180 !== 0) {
                sizeX = depth;
                sizeY = width;
            }
            let metalness = 0;
            if (color === LID_COLOR) {
                metalness = 0.6;
            }
            const part = new THREE.Mesh(
                new THREE.BoxGeometry(sizeX * SCALE, sizeY * SCALE, height * SCALE),
                new THREE.MeshStandardMaterial({ color: color, roughness: 0.5, metalness: metalness }));
            let z = (BOARD.thickness / 2 + height / 2) * SCALE;
            if (side !== "T") {
                z = -z;
            }
            part.position.set((x - BOARD.centreX) * SCALE, (y - BOARD.centreY) * SCALE, z);
            group.add(part);
        }

        // J1 and J3: the 2 x 4 header pads at the +x end, in gold
        const padMaterial = new THREE.MeshStandardMaterial({ color: 0xd4af37, metalness: 0.8, roughness: 0.3 });
        for (const padX of [148.6, 151.14]) {
            for (let k = 0; k < 4; k++) {
                const pad = new THREE.Mesh(new THREE.BoxGeometry(1.2 * SCALE, 1.6 * SCALE, 0.05 * SCALE), padMaterial);
                const padY = -70.8 + (k - 1.5) * 2.0;
                pad.position.set((padX - BOARD.centreX) * SCALE, (padY - BOARD.centreY) * SCALE,
                    (BOARD.thickness / 2 + 0.03) * SCALE);
                group.add(pad);
            }
        }

        // Board axes (x toward the header, y across, z out of the top) to chip axes: x stays, and y
        // and z reverse.
        const chip = new THREE.Group();
        chip.add(group);
        group.rotation.x = Math.PI;
        chip.userData.size = BOARD.width * SCALE;
        return chip;
    }

    // The chip-from-rocket matrix for a mounting like ["+y", "-z", "-x"] (rocket x, y, z = chip ...)
    function mountMatrix(axes) {
        function column(name) {
            const v = [0, 0, 0];
            let sign = 1;
            if (name[0] === "-") {
                sign = -1;
            }
            v["xyz".indexOf(name[1])] = sign;
            return v;
        }
        const [a, b, c] = axes.map(column);
        return new THREE.Matrix4().set(
            a[0], b[0], c[0], 0,
            a[1], b[1], c[1], 0,
            a[2], b[2], c[2], 0,
            0, 0, 0, 1);
    }

    class View {
        constructor(canvas) {
            this.canvas = canvas;
            this.renderer = new THREE.WebGLRenderer({ canvas, antialias: true });
            this.renderer.setPixelRatio(Math.min(root.devicePixelRatio || 1, 2));
            this.scene = new THREE.Scene();
            this.camera = new THREE.PerspectiveCamera(35, 1, 0.01, 50);
            this.world = new THREE.Group();
            this.world.rotation.x = -Math.PI / 2;    // a z-up world in a y-up scene
            this.scene.add(this.world);
            this.scene.add(new THREE.HemisphereLight(0xffffff, 0x404448, 1.6));
            const sun = new THREE.DirectionalLight(0xffffff, 1.8);
            sun.position.set(1.5, 3, 2);
            this.scene.add(sun);
            // The attitude turns this group (chip axes to world).
            this.body = new THREE.Group();
            this.world.add(this.body);
            this.target = new THREE.Quaternion();
            this.mode = "rocket";
            this.axes = ["+y", "-z", "-x"];
            this.controls = new THREE.OrbitControls(this.camera, canvas);
            this.controls.enableDamping = true;
            this.controls.enablePan = false;
            this.setTheme("dark");
            this.build();
            this.frame = this.frame.bind(this);
            requestAnimationFrame(this.frame);
        }

        setTheme(name) {
            this.colors = COLORS[name] || COLORS.dark;
            this.scene.background = new THREE.Color(this.colors.bg);
            if (this.grid) {
                this.world.remove(this.grid);
                this.grid.geometry.dispose();
            }
            this.grid = new THREE.GridHelper(4, 40, this.colors.grid, this.colors.grid2);
            // GridHelper lies in x-z. Lay it in the world's x-y.
            this.grid.rotation.x = Math.PI / 2;
            this.grid.position.z = -0.3;
            this.world.add(this.grid);
            if (this.model) {
                this.build();
            }
        }

        setMounting(axes) {
            this.axes = axes;
            if (this.mode === "rocket") {
                this.build();
            }
        }

        setMode(mode) {
            this.mode = mode;
            this.build();
        }

        build() {
            if (this.model) {
                this.body.remove(this.model);
            }
            if (this.mode === "rocket") {
                const model = rocket(this.colors);
                const mount = new THREE.Group();
                mount.matrixAutoUpdate = false;
                mount.matrix.copy(mountMatrix(this.axes));
                mount.add(model);
                mount.add(new THREE.AxesHelper(0.09));    // rocket axes: x red, y green, z (nose) blue
                this.model = mount;
                this.size = model.userData.size;
            } else {
                const model = board(this.colors);
                model.add(new THREE.AxesHelper(0.25));    // chip axes
                this.model = model;
                this.size = 0.4;
            }
            this.body.add(this.model);
            const distance = this.size * 2.6;
            this.camera.position.set(distance * 0.75, distance * 0.35, distance * 0.75);
            this.controls.target.set(0, 0, 0);
            this.controls.update();
        }

        // q: chip to world, as [w, x, y, z]
        setAttitude(q) {
            this.target.set(q[1], q[2], q[3], q[0]);
            this.haveAttitude = true;
        }

        resize() {
            const width = this.canvas.clientWidth;
            const height = this.canvas.clientHeight;
            if (!width || !height) {
                return;
            }
            this.renderer.setSize(width, height, false);
            this.camera.aspect = width / height;
            this.camera.updateProjectionMatrix();
        }

        frame() {
            requestAnimationFrame(this.frame);
            // Hidden, for example behind another tab on a phone: don't draw.
            if (!this.canvas.clientWidth) {
                return;
            }
            const pixelWidth = Math.round(this.canvas.clientWidth * this.renderer.getPixelRatio());
            if (this.canvas.width !== pixelWidth) {
                this.resize();
            }
            // The readings arrive about 20 times a second. Ease toward the latest, so the motion
            // looks smooth.
            if (this.haveAttitude) {
                this.body.quaternion.slerp(this.target, 0.35);
            }
            this.controls.update();
            this.renderer.render(this.scene, this.camera);
        }
    }

    root.TinyView = { View };
})(this);
