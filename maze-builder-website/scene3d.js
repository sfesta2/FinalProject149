// The 3D view: the maze as it would be laid out on the floor, with a box on
// every wall square, and the team's Yahboom MicroROS V2 minicar standing on
// the start square. Drag to turn, scroll or use the buttons to zoom, click
// anything to see what it is. Plain WebGL, no libraries, so it works offline.
//
// Sizes are millimetres. The robot follows the maker's size drawing (188.7
// long, 195.4 wide, 163 tall). One maze square is 350 mm, as in robot.py.
// Robot axes: x forward (camera end), y up, z to its right.
// World axes: x along the map's columns, z along its rows, y up.
(() => {
  const byId = id => document.getElementById(id);
  const canvas = byId("scene");
  const gl = canvas.getContext("webgl", { antialias: true, alpha: true });
  if (!gl) {
    byId("scene-panel").classList.add("no-3d");
    return;
  }

  const SQUARE = 350;
  // ASSUMED size and colour of the wall boxes (width, height, depth).
  // Change these three numbers to the real boxes' measurements in mm.
  const BOX = [300, 250, 300];
  const KRAFT = [0.77, 0.6, 0.42], TAPE = [0.9, 0.82, 0.62];

  // ---- Mesh building: every vertex is position, normal, colour, part id ----
  let mesh = [];
  let part = 0;
  let tilt = null; // optional rotation about the z axis: { angle, x, y }

  function vertex(p, n, colour) {
    let [x, y, z] = p;
    let [nx, ny, nz] = n;
    if (tilt) {
      const sin = Math.sin(tilt.angle), cos = Math.cos(tilt.angle);
      const dx = x - tilt.x, dy = y - tilt.y;
      x = tilt.x + dx * cos - dy * sin;
      y = tilt.y + dx * sin + dy * cos;
      [nx, ny] = [nx * cos - ny * sin, nx * sin + ny * cos];
    }
    mesh.push(x, y, z, nx, ny, nz, colour[0], colour[1], colour[2], part);
  }
  function quad(a, b, c, d, na, nb, nc, nd, colour) {
    vertex(a, na, colour); vertex(b, nb, colour); vertex(c, nc, colour);
    vertex(a, na, colour); vertex(c, nc, colour); vertex(d, nd, colour);
  }
  function flat(a, b, c, d, n, colour) { quad(a, b, c, d, n, n, n, n, colour); }

  function box(cx, cy, cz, sx, sy, sz, colour, top = colour) {
    const x0 = cx - sx / 2, x1 = cx + sx / 2, y0 = cy - sy / 2, y1 = cy + sy / 2, z0 = cz - sz / 2, z1 = cz + sz / 2;
    flat([x0, y1, z0], [x1, y1, z0], [x1, y1, z1], [x0, y1, z1], [0, 1, 0], top);
    flat([x0, y0, z0], [x1, y0, z0], [x1, y0, z1], [x0, y0, z1], [0, -1, 0], colour);
    flat([x1, y0, z0], [x1, y1, z0], [x1, y1, z1], [x1, y0, z1], [1, 0, 0], colour);
    flat([x0, y0, z0], [x0, y1, z0], [x0, y1, z1], [x0, y0, z1], [-1, 0, 0], colour);
    flat([x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1], [0, 0, 1], colour);
    flat([x0, y0, z0], [x1, y0, z0], [x1, y1, z0], [x0, y1, z0], [0, 0, -1], colour);
  }

  const AXES = {
    x: [[0, 1, 0], [0, 0, 1], [1, 0, 0]],
    y: [[0, 0, 1], [1, 0, 0], [0, 1, 0]],
    z: [[1, 0, 0], [0, 1, 0], [0, 0, 1]]
  };
  function cylinder(centre, radius, length, axis, colour, capColour = colour, segments = 32) {
    const [u, v, w] = AXES[axis];
    const point = (angle, side, r = radius) => centre.map((value, i) =>
      value + (u[i] * Math.cos(angle) + v[i] * Math.sin(angle)) * r + w[i] * side * length / 2);
    const normal = angle => u.map((value, i) => value * Math.cos(angle) + v[i] * Math.sin(angle));
    for (let index = 0; index < segments; index++) {
      const a = (index / segments) * Math.PI * 2, b = ((index + 1) / segments) * Math.PI * 2;
      quad(point(a, -1), point(b, -1), point(b, 1), point(a, 1), normal(a), normal(b), normal(b), normal(a), colour);
      for (const side of [-1, 1]) {
        const out = w.map(value => value * side);
        vertex(point(0, side, 0), out, capColour); vertex(point(a, side), out, capColour); vertex(point(b, side), out, capColour);
      }
    }
  }

  function sphere(centre, radius, colour, rings = 10, segments = 18) {
    const at = (i, j) => {
      const lat = (i / rings - 0.5) * Math.PI, lon = (j / segments) * Math.PI * 2;
      return [Math.cos(lat) * Math.cos(lon), Math.sin(lat), Math.cos(lat) * Math.sin(lon)];
    };
    const place = n => n.map((value, i) => centre[i] + value * radius);
    for (let i = 0; i < rings; i++) for (let j = 0; j < segments; j++) {
      const a = at(i, j), b = at(i, j + 1), c = at(i + 1, j + 1), d = at(i + 1, j);
      quad(place(a), place(b), place(c), place(d), a, b, c, d, colour);
    }
  }

  // A flat plate: an outline of [x, z] points extruded from y0 up to y1.
  function plate(outline, y0, y1, colour) {
    const count = outline.length;
    const mx = outline.reduce((sum, p) => sum + p[0], 0) / count;
    const mz = outline.reduce((sum, p) => sum + p[1], 0) / count;
    for (let index = 0; index < count; index++) {
      const [ax, az] = outline[index], [bx, bz] = outline[(index + 1) % count];
      for (const [y, up] of [[y1, 1], [y0, -1]]) {
        vertex([mx, y, mz], [0, up, 0], colour); vertex([ax, y, az], [0, up, 0], colour); vertex([bx, y, bz], [0, up, 0], colour);
      }
      const length = Math.hypot(bx - ax, bz - az) || 1;
      flat([ax, y0, az], [bx, y0, bz], [bx, y1, bz], [ax, y1, az], [(bz - az) / length, 0, -(bx - ax) / length], colour);
    }
  }
  function rounded(cx, halfLength, halfWidth, power, clip) {
    const points = [];
    for (let index = 0; index < 72; index++) {
      const angle = (index / 72) * Math.PI * 2;
      const cos = Math.cos(angle), sin = Math.sin(angle);
      let x = cx + halfLength * Math.sign(cos) * Math.abs(cos) ** (2 / power);
      let z = halfWidth * Math.sign(sin) * Math.abs(sin) ** (2 / power);
      if (clip) [x, z] = clip(x, z);
      points.push([x, z]);
    }
    return points;
  }

  // ---- What each clickable thing is ----
  const PARTS = {
    1: ["LiDAR", "A spinning laser range finder. After every move the planner uses it to check the squares next to the robot against the map."],
    2: ["Camera", "A Wi-Fi camera at the front. It takes the photo of each target."],
    3: ["Pan-tilt mount", "Two small servos that aim the camera left-right and up-down."],
    4: ["Control board", "An ESP32 board running micro-ROS. It sends sensor data to the laptop over Wi-Fi, where the planning runs, and drives the motors."],
    5: ["Drive wheels", "Two powered wheels at the front. Turning them at different speeds steers the robot."],
    6: ["Motors", "One motor per drive wheel. Their readings feed the odometry that tells how far the robot has moved."],
    7: ["Battery", "The battery pack, between the two plates."],
    8: ["Ball caster", "A free-rolling ball that holds up the back of the robot."],
    9: ["Chassis plates", "Two plates that carry everything. The top one is cut away beside the wheels."],
    10: ["Standoffs", "Brass spacers that hold the plates and decks apart."],
    11: ["Wiring", "Cables between the control board, the LiDAR and the camera."],
    12: ["LiDAR deck", "A small raised plate that lifts the LiDAR above the camera so its view is clear all the way round."]
  };
  const WALL = 1000, TARGET = 20000, FLOOR = 40000, START = 60000, ROUTE = 60001, FRAME = 70000;

  // ---- The robot ----
  const BLACK = [0.11, 0.12, 0.13], PLATE = [0.2, 0.21, 0.23], TIRE = [0.06, 0.06, 0.07];
  const BLUE = [0.1, 0.36, 0.98], NAVY = [0.05, 0.17, 0.55], STEEL = [0.74, 0.76, 0.78];
  const BRASS = [0.82, 0.64, 0.24], BOARD = [0.07, 0.16, 0.13], CHIP = [0.04, 0.04, 0.05], WHITE = [0.9, 0.9, 0.87];

  part = 9;
  plate(rounded(-22, 72, 52, 3), 19, 22, BLACK);
  plate(rounded(0, 94, 90, 2.15, (x, z) => (x > 12 && x < 84 && Math.abs(z) > 67 ? [x, 67 * Math.sign(z)] : [x, z])), 66.5, 69.5, PLATE);
  part = 7;
  box(-18, 35, 0, 72, 22, 42, NAVY);
  part = 10;
  for (const [x, z] of [[-70, 30], [-70, -30], [-6, 44], [-6, -44], [30, 26], [30, -26]]) {
    cylinder([x, 44.2, z], 2.6, 44.5, "y", BRASS, BRASS, 12);
  }
  for (const [x, z] of [[-67, 29], [-67, -29], [-9, 29], [-9, -29]]) {
    cylinder([x, 96.5, z], 2.6, 54, "y", BRASS, BRASS, 12);
  }
  for (const side of [-1, 1]) {
    part = 5;
    cylinder([47, 33, side * 84], 33, 27, "z", TIRE, TIRE, 44);
    cylinder([47, 33, side * 84], 23, 28.5, "z", BLUE, BLUE, 36);
    cylinder([47, 33, side * 84], 15, 29.5, "z", NAVY, NAVY, 28);
    cylinder([47, 33, side * 84], 5, 30.5, "z", STEEL, STEEL, 16);
    for (let spoke = 0; spoke < 6; spoke++) {
      const angle = (spoke / 6) * Math.PI * 2;
      cylinder([47 + Math.cos(angle) * 19, 33 + Math.sin(angle) * 19, side * 84], 2.6, 30, "z", BLUE, STEEL, 10);
    }
    part = 6;
    cylinder([47, 33, side * 44], 12.5, 50, "z", STEEL, STEEL, 24);
    box(47, 50, side * 58, 30, 31, 3, BLACK);
  }
  part = 8;
  cylinder([-72, 14, 0], 9, 11, "y", STEEL, STEEL, 20);
  sphere([-72, 7.5, 0], 7.5, STEEL);
  part = 4;
  box(-38, 95, 0, 70, 2, 70, BOARD);
  box(-48, 99.5, 12, 18, 7, 26, CHIP);
  box(-28, 98.5, -14, 18, 5, 16, STEEL);
  box(-14, 99, 20, 8, 6, 12, WHITE);
  box(-70, 99.5, 0, 8, 7, 13, STEEL);
  box(-20, 101, -24, 10, 10, 10, CHIP);
  part = 11;
  [[0.95, 0.8, 0.1], [0.1, 0.6, 0.3], [0.85, 0.15, 0.12], [0.95, 0.5, 0.1]].forEach((colour, index) => {
    cylinder([-6, 83, 8 + index * 3.2], 1.1, 27, "y", colour, colour, 8);
  });
  part = 12;
  box(-38, 125.5, 0, 72, 3, 72, BLACK);
  part = 1;
  box(-38, 137, 0, 48, 20, 48, BLACK);
  cylinder([-38, 155, 0], 22, 16, "y", CHIP, [0.1, 0.1, 0.11], 40);
  cylinder([-38, 152, 0], 22.4, 5, "y", [0.16, 0.16, 0.19], CHIP, 40);
  part = 3;
  box(52, 76, 0, 30, 13, 26, BLACK);
  tilt = { angle: -0.3, x: 56, y: 82 };
  box(56, 98, 18.5, 24, 34, 3, BLACK);
  box(56, 98, -18.5, 24, 34, 3, BLACK);
  box(62, 116, 0, 30, 3, 40, BLACK);
  part = 2;
  tilt = { angle: -0.24, x: 78, y: 92 };
  box(72, 112, 0, 8, 30, 30, [0.17, 0.17, 0.19]);
  box(78, 112, 0, 3, 46, 40, CHIP);
  cylinder([82, 124, 0], 5.5, 7, "x", CHIP, [0.3, 0.05, 0.06], 20);
  box(80, 100, 0, 2, 8, 22, WHITE);
  tilt = null;
  const robotMesh = new Float32Array(mesh);

  // ---- The maze, rebuilt whenever the map changes ----
  const FLOOR_COLOUR = [0.95, 0.96, 0.93], LINE = [0.72, 0.77, 0.7], GREEN = [0.14, 0.52, 0.35], SUN = [0.97, 0.79, 0.27], INK = [0.07, 0.1, 0.09];
  const DIGITS = { 1: "010110010010111", 2: "111001111100111", 3: "111001111001111", 4: "101101111001001" };
  const centre = (x, y) => [(x + 0.5) * SQUARE, (y + 0.5) * SQUARE];
  let maze = { columns: 0, rows: 0 };
  let run = null;

  // Reads the map being edited straight from app.js (its top-level variables).
  function readMap() {
    const cellsOf = ids => ids.map(id => coordinates(id));
    return {
      columns: width, rows: height, step,
      walls: new Set(walls), targets: cellsOf(targets),
      start: start === null ? null : coordinates(start), heading: initialHeading
    };
  }

  function buildMaze() {
    mesh = [];
    maze = readMap();
    const { columns, rows } = maze;
    if (!columns) return new Float32Array(0);
    // After a run, show the maze as the robot found it and the route it drove.
    const found = run && maze.step === 4 && run.map.length === rows && run.map[0].length === columns ? run : null;
    maze.found = found;
    // Without a run, a previewed route (see planRoute) is drawn the same way.
    const route = found ? found.path : plan;

    part = FLOOR;
    box(columns * SQUARE / 2, -12, rows * SQUARE / 2, columns * SQUARE + 40, 20, rows * SQUARE + 40, LINE);
    for (let y = 0; y < rows; y++) for (let x = 0; x < columns; x++) {
      const id = y * columns + x;
      const [cx, cz] = centre(x, y);
      const target = maze.targets.findIndex(cell => cell[0] === x && cell[1] === y);
      const value = found ? found.map[y][x] : Number(maze.walls.has(id));
      part = FLOOR + id;
      box(cx, -1, cz, SQUARE - 8, 2, SQUARE - 8, FLOOR_COLOUR);

      if (target >= 0) {
        part = TARGET + id;
        box(cx, BOX[1] / 2, cz, BOX[0], BOX[1], BOX[2], GREEN);
        // The target's number, laid out on top of its box in small blocks.
        [...DIGITS[target + 1]].forEach((bit, index) => {
          if (bit === "1") box(cx + (index % 3 - 1) * 46, BOX[1] + 5, cz + (Math.floor(index / 3) - 2) * 46, 42, 10, 42, SUN);
        });
      } else if (value === 1 || value === 3) {
        part = WALL + id;
        box(cx, BOX[1] / 2, cz, BOX[0], BOX[1], BOX[2], KRAFT);
        box(cx, BOX[1] + 0.6, cz, 46, 1.2, BOX[2], TAPE);
        // Found blocked although mapped as open: a yellow band round the box.
        if (value === 3) box(cx, BOX[1] / 2, cz, BOX[0] + 8, 56, BOX[2] + 8, SUN);
      } else if (value === 2) {
        // Mapped as a wall but found open: only an outline is left on the floor.
        part = FRAME + id;
        const half = SQUARE / 2 - 30;
        for (const [dx, dz, sx, sz] of [[0, -half, 2 * half, 14], [0, half, 2 * half, 14], [-half, 0, 14, 2 * half], [half, 0, 14, 2 * half]]) {
          box(cx + dx, 5, cz + dz, sx, 10, sz, INK);
        }
      }
    }

    if (maze.start) {
      part = START;
      const [cx, cz] = centre(...maze.start);
      box(cx, 1.5, cz, SQUARE - 30, 3, SQUARE - 30, SUN);
    }
    if (route) {
      part = ROUTE;
      for (let index = 1; index < route.length; index++) {
        const [ax, az] = centre(...route[index - 1]), [bx, bz] = centre(...route[index]);
        box((ax + bx) / 2, 5, (az + bz) / 2, Math.abs(bx - ax) + 34, 4, Math.abs(bz - az) + 34, GREEN);
      }
    }
    return new Float32Array(mesh);
  }

  // ---- WebGL ----
  function shader(type, source) {
    const made = gl.createShader(type);
    gl.shaderSource(made, source);
    gl.compileShader(made);
    return made;
  }
  const program = gl.createProgram();
  gl.attachShader(program, shader(gl.VERTEX_SHADER, `
    attribute vec3 position, normal, colour;
    attribute float id;
    uniform mat4 camera, model;
    uniform mat3 turn;
    uniform float chosen;
    varying vec3 vNormal, vColour, vId;
    varying float vChosen;
    void main() {
      vNormal = turn * normal;
      vColour = colour;
      vId = vec3(mod(id, 256.0), mod(floor(id / 256.0), 256.0), floor(id / 65536.0)) / 255.0;
      vChosen = abs(id - chosen) < 0.5 ? 1.0 : 0.0;
      gl_Position = camera * model * vec4(position, 1.0);
    }`));
  gl.attachShader(program, shader(gl.FRAGMENT_SHADER, `
    #ifdef GL_FRAGMENT_PRECISION_HIGH
    precision highp float;
    #else
    precision mediump float;
    #endif
    uniform bool picking;
    varying vec3 vNormal, vColour, vId;
    varying float vChosen;
    void main() {
      if (picking) { gl_FragColor = vec4(vId, 1.0); return; }
      vec3 n = normalize(vNormal);
      vec3 key = normalize(vec3(0.4, 0.85, 0.55));
      float lit = max(dot(n, key), 0.0);
      float fill = max(dot(n, normalize(vec3(-0.7, 0.15, 0.5))), 0.0);
      float shine = pow(max(dot(n, normalize(key + vec3(0.0, 0.0, 1.0))), 0.0), 30.0);
      vec3 shade = vColour * (0.42 + 0.62 * lit + 0.22 * fill) + vec3(0.14) * shine;
      gl_FragColor = vec4(mix(shade, vec3(1.0, 0.82, 0.2), vChosen * 0.6), 1.0);
    }`));
  gl.linkProgram(program);
  gl.useProgram(program);
  const slot = name => gl.getAttribLocation(program, name);
  const uniform = name => gl.getUniformLocation(program, name);
  const robotBuffer = gl.createBuffer(), mazeBuffer = gl.createBuffer();
  gl.bindBuffer(gl.ARRAY_BUFFER, robotBuffer);
  gl.bufferData(gl.ARRAY_BUFFER, robotMesh, gl.STATIC_DRAW);
  let mazeCount = 0;
  gl.enable(gl.DEPTH_TEST);
  gl.clearColor(0, 0, 0, 0);

  // An off-screen copy drawn in "part id" colours, read back on click.
  const pickFrame = gl.createFramebuffer(), pickColour = gl.createTexture(), pickDepth = gl.createRenderbuffer();
  function sizePickFrame(wide, tall) {
    gl.bindTexture(gl.TEXTURE_2D, pickColour);
    gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA, wide, tall, 0, gl.RGBA, gl.UNSIGNED_BYTE, null);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.NEAREST);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_S, gl.CLAMP_TO_EDGE);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_T, gl.CLAMP_TO_EDGE);
    gl.bindRenderbuffer(gl.RENDERBUFFER, pickDepth);
    gl.renderbufferStorage(gl.RENDERBUFFER, gl.DEPTH_COMPONENT16, wide, tall);
    gl.bindFramebuffer(gl.FRAMEBUFFER, pickFrame);
    gl.framebufferTexture2D(gl.FRAMEBUFFER, gl.COLOR_ATTACHMENT0, gl.TEXTURE_2D, pickColour, 0);
    gl.framebufferRenderbuffer(gl.FRAMEBUFFER, gl.DEPTH_ATTACHMENT, gl.RENDERBUFFER, pickDepth);
    gl.bindFramebuffer(gl.FRAMEBUFFER, null);
  }

  // Column-major 4x4 matrices.
  function multiply(a, b) {
    const out = new Array(16).fill(0);
    for (let column = 0; column < 4; column++) for (let row = 0; row < 4; row++) {
      for (let k = 0; k < 4; k++) out[column * 4 + row] += a[k * 4 + row] * b[column * 4 + k];
    }
    return out;
  }
  const IDENTITY = [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1];
  const move = (x, y, z) => [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, x, y, z, 1];
  const aroundX = a => [1, 0, 0, 0, 0, Math.cos(a), Math.sin(a), 0, 0, -Math.sin(a), Math.cos(a), 0, 0, 0, 0, 1];
  const aroundY = a => [Math.cos(a), 0, -Math.sin(a), 0, 0, 1, 0, 0, Math.sin(a), 0, Math.cos(a), 0, 0, 0, 0, 1];
  const corner = m => [m[0], m[1], m[2], m[4], m[5], m[6], m[8], m[9], m[10]];
  function lens(fieldOfView, aspect, near, far) {
    const f = 1 / Math.tan(fieldOfView / 2);
    return [f / aspect, 0, 0, 0, 0, f, 0, 0, 0, 0, (far + near) / (near - far), -1, 0, 0, (2 * far * near) / (near - far), 0];
  }

  // ---- View state ----
  const FIELD = 0.5;
  const view = { yaw: -0.75, pitch: 0.3, distance: 600, target: [0, 80, 0] };
  let goal = null;        // where the view is gliding to
  let chosen = -1;        // id of the clicked thing
  let robot = { x: 0, z: 0, angle: 0 };
  let replay = null;      // { steps, index, t, summary } while the robot is driving a route
  let plan = null;        // squares of the previewed route, drawn on the floor
  let dirty = true;
  let solo = false;       // true: the maze is put away and only the robot is shown

  // Where the robot stands: on the start square, or parked beside the maze.
  function restRobot() {
    if (maze.start) {
      const [x, z] = centre(...maze.start);
      robot = { x, z, angle: (maze.heading || 0) * Math.PI / 2 };
    } else if (maze.columns) {
      robot = { x: -SQUARE * 0.7, z: maze.rows * SQUARE - SQUARE / 2, angle: 0 };
    } else {
      robot = { x: 0, z: 0, angle: 0 };
    }
  }
  function aspect() { return canvas.clientWidth / Math.max(canvas.clientHeight, 1); }
  const fit = radius => radius / Math.sin(FIELD / 2) / Math.min(1, aspect());
  function lookAt(what) {
    if (what === "maze" && maze.columns) {
      const wide = maze.columns * SQUARE, deep = maze.rows * SQUARE;
      goal = { yaw: -0.42, pitch: 0.78, distance: fit(Math.hypot(wide, deep) / 2 * 1.04), target: [wide / 2, 0, deep / 2] };
    } else {
      goal = { yaw: -0.75 - robot.angle, pitch: 0.3, distance: 520 / Math.min(1, aspect()), target: [robot.x, 80, robot.z] };
    }
  }
  const farthest = () => Math.max(1600, fit(Math.hypot(maze.columns, maze.rows) * SQUARE));

  function drawMesh(buffer, count, model, turn) {
    if (!count) return;
    gl.bindBuffer(gl.ARRAY_BUFFER, buffer);
    [["position", 3, 0], ["normal", 3, 12], ["colour", 3, 24], ["id", 1, 36]].forEach(([name, size, offset]) => {
      gl.enableVertexAttribArray(slot(name));
      gl.vertexAttribPointer(slot(name), size, gl.FLOAT, false, 40, offset);
    });
    gl.uniformMatrix4fv(uniform("model"), false, new Float32Array(model));
    gl.uniformMatrix3fv(uniform("turn"), false, new Float32Array(corner(turn)));
    gl.drawArrays(gl.TRIANGLES, 0, count);
  }

  function draw(picking) {
    const scale = Math.min(devicePixelRatio || 1, 2);
    const wide = Math.round(canvas.clientWidth * scale), tall = Math.round(canvas.clientHeight * scale);
    if (!wide || !tall) return false;
    if (canvas.width !== wide || canvas.height !== tall) {
      canvas.width = wide;
      canvas.height = tall;
      sizePickFrame(wide, tall);
    }
    gl.bindFramebuffer(gl.FRAMEBUFFER, picking ? pickFrame : null);
    gl.viewport(0, 0, wide, tall);
    gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
    const turn = multiply(aroundX(view.pitch), aroundY(view.yaw));
    const eye = multiply(move(0, 0, -view.distance), multiply(turn, move(-view.target[0], -view.target[1], -view.target[2])));
    const camera = multiply(lens(FIELD, wide / tall, view.distance * 0.08, view.distance * 4 + 12000), eye);
    gl.uniformMatrix4fv(uniform("camera"), false, new Float32Array(camera));
    gl.uniform1i(uniform("picking"), picking ? 1 : 0);
    gl.uniform1f(uniform("chosen"), chosen);
    if (!solo) drawMesh(mazeBuffer, mazeCount, IDENTITY, turn);
    const spin = aroundY(robot.angle);
    drawMesh(robotBuffer, robotMesh.length / 10, multiply(move(robot.x, 0, robot.z), spin), multiply(turn, spin));
    return true;
  }

  // ---- Telling the page what was clicked ----
  function describe(id) {
    const cell = code => {
      const index = id - code;
      return "(" + (index % maze.columns) + ", " + Math.floor(index / maze.columns) + ")";
    };
    if (PARTS[id]) return PARTS[id];
    if (id === START) return ["Start square " + "(" + maze.start.join(", ") + ")", "Where the robot begins and where it must return after photographing every target."];
    if (id === ROUTE) return maze.found
      ? ["Route driven", "The squares the robot actually drove through on its last run, in order."]
      : ["Planned route", "The route A* plans on your map: to a free square next to every target, then back to the start."];
    if (id >= FRAME) return ["Open square " + cell(FRAME), "The map said there was a wall here, but the robot's LiDAR found the square free, so it re-planned."];
    if (id >= FLOOR) return id === FLOOR ? ["Maze floor", "Each square is 35 cm across."] : ["Open square " + cell(FLOOR), "A free square the robot can drive through. Each square is 35 cm across."];
    if (id >= TARGET) return ["Target at " + cell(TARGET), "The robot stops on a free square next to it and takes its photo."];
    if (id >= WALL) {
      const index = id - WALL;
      const surprise = maze.found && maze.found.map[Math.floor(index / maze.columns)][index % maze.columns] === 3;
      return ["Wall box at " + cell(WALL), surprise
        ? "Not on the map: the robot's LiDAR found this square blocked and re-planned around it."
        : "A box standing on a square marked as a wall."];
    }
    return null;
  }
  function choose(id) {
    const told = id > 0 ? describe(id) : null;
    chosen = told ? id : -1;
    byId("part-name").textContent = told ? told[0] : solo ? "MicroROS V2" : "Click anything";
    byId("part-text").textContent = told ? told[1] : solo
      ? "Our Yahboom minicar: LiDAR, front camera, two drive wheels. 189 × 195 × 163 mm. Click a part to see what it is."
      : "Click a part of the robot or a square of the maze to see what it is.";
  }
  // Shows a line about what the robot is doing, in place of a clicked part.
  function say(title, text) {
    chosen = -1;
    if (byId("part-name").textContent !== title) byId("part-name").textContent = title;
    if (byId("part-text").textContent !== text) byId("part-text").textContent = text;
  }

  // ---- Driving a route ----
  const facing = (dx, dy) => Math.atan2(-dy, dx);
  function moveStep(from, to) {
    const [ax, az] = centre(...from), [bx, bz] = centre(...to);
    return { ax, az, bx, bz, angle: facing(to[0] - from[0], to[1] - from[1]), ms: 450 };
  }

  // Plans on the drawn map with the same A* search as the planner (search.py
  // and main.py), so the preview takes the route the robot would first plan:
  //  - a state is (square, targets still to photograph);
  //  - successors are the free squares to the left, right, up and down, in
  //    that order, each move costing 1;
  //  - a target leaves the list once the robot stands on a free square next
  //    to it (a "picture position");
  //  - the goal is to be back on the start square with no targets left;
  //  - the frontier is ordered by cost so far + heuristic, ties going to the
  //    entry pushed first, and a state is expanded only the first time it is
  //    popped;
  //  - the heuristic is manhattanTourHeuristic: the larger of the distance
  //    home and, over the targets left, the shortest "to a picture position
  //    and from there home" distance.
  // Returns { cells, steps, moves, expanded } or { problem }.
  function planRoute() {
    const { columns, rows, targets: goals } = maze;
    if (!maze.start) return { problem: "Set the start square first." };
    if (!goals.length) return { problem: "Place at least one target first." };

    // The grid as map.json stores it: walls and targets are occupied.
    const occupied = new Set(maze.walls);
    goals.forEach(([x, y]) => occupied.add(y * columns + x));
    const free = (x, y) => x >= 0 && y >= 0 && x < columns && y < rows && !occupied.has(y * columns + x);
    const neighbours = (x, y) => [[x - 1, y], [x + 1, y], [x, y - 1], [x, y + 1]];
    const distance = (a, b) => Math.abs(a[0] - b[0]) + Math.abs(a[1] - b[1]);

    const picturePositions = goals.map(([x, y]) => neighbours(x, y).filter(cell => free(...cell)));
    if (picturePositions.some(list => !list.length)) {
      return { problem: "A target has no free square next to it, so the robot cannot photograph it." };
    }
    // The targets still to photograph are kept as a bit mask.
    const stillLeft = (remaining, cell) => goals.reduce((mask, goal, index) =>
      remaining & (1 << index) && !picturePositions[index].some(spot => distance(spot, cell) === 0) ? mask | (1 << index) : mask, 0);

    const home = maze.start;
    function heuristic(cell, remaining) {
      let estimate = distance(cell, home);
      goals.forEach((goal, index) => {
        if (!(remaining & (1 << index))) return;
        const cost = Math.min(...picturePositions[index].map(spot => distance(cell, spot) + distance(spot, home)));
        estimate = Math.max(estimate, cost);
      });
      return estimate;
    }

    // A binary heap ordered by (priority, order pushed), like util.PriorityQueue.
    const heap = [];
    let pushed = 0;
    const before = (a, b) => a.priority < b.priority || (a.priority === b.priority && a.order < b.order);
    function push(node, priority) {
      node.priority = priority;
      node.order = pushed++;
      let at = heap.push(node) - 1;
      while (at > 0) {
        const parent = (at - 1) >> 1;
        if (!before(heap[at], heap[parent])) break;
        [heap[at], heap[parent]] = [heap[parent], heap[at]];
        at = parent;
      }
    }
    function pop() {
      const top = heap[0], last = heap.pop();
      if (heap.length) {
        heap[0] = last;
        for (let at = 0; ;) {
          const left = 2 * at + 1, right = left + 1;
          let least = at;
          if (left < heap.length && before(heap[left], heap[least])) least = left;
          if (right < heap.length && before(heap[right], heap[least])) least = right;
          if (least === at) break;
          [heap[at], heap[least]] = [heap[least], heap[at]];
          at = least;
        }
      }
      return top;
    }

    const everything = (1 << goals.length) - 1;
    const expanded = new Set();
    push({ cell: home, remaining: stillLeft(everything, home), cost: 0, parent: null }, 0);
    let goal = null;
    while (heap.length) {
      const node = pop();
      if (distance(node.cell, home) === 0 && !node.remaining) { goal = node; break; }
      const key = (node.cell[1] * columns + node.cell[0]) * (everything + 1) + node.remaining;
      if (expanded.has(key)) continue;
      expanded.add(key);
      for (const next of neighbours(...node.cell)) {
        if (!free(...next)) continue;
        const child = { cell: next, remaining: stillLeft(node.remaining, next), cost: node.cost + 1, parent: node };
        push(child, child.cost + heuristic(child.cell, child.remaining));
      }
    }
    if (!goal) return { problem: "No route photographs all targets and returns home on this map." };

    const nodes = [];
    for (let node = goal; node; node = node.parent) nodes.unshift(node);
    const cells = [], steps = [];
    let had = everything;
    nodes.forEach((node, index) => {
      if (index) steps.push(moveStep(cells[index - 1], node.cell));
      cells.push(node.cell);
      // Stop and turn to each target that this square photographs.
      goals.forEach(([tx, ty], target) => {
        if (!(had & ~node.remaining & (1 << target))) return;
        const [x, z] = centre(...node.cell);
        steps.push({ ax: x, az: z, bx: x, bz: z, angle: facing(tx - node.cell[0], ty - node.cell[1]), ms: 900,
          note: ["Photo of target " + (target + 1), "The robot stops on a free square next to the target and photographs it."] });
      });
      had = node.remaining;
    });
    return { cells, steps, moves: cells.length - 1, expanded: expanded.size };
  }

  function drive(steps, summary) {
    showOnly(false);
    replay = { steps, index: 0, t: 0, summary };
    say(...(steps[0].note || summary));
  }
  // One button: before the robot has run, it previews the planned route on
  // the drawn map; once a run has come back, it replays what the robot drove.
  function showDriveButton() {
    byId("replay").hidden = solo || !maze.start;
    byId("replay").textContent = maze.found ? "Replay run" : "Preview run";
  }
  byId("replay").onclick = () => {
    if (dirty) refresh(); // act on the map as it is now, not as last drawn
    if (maze.found) {
      const path = maze.found.path;
      if (path.length < 2) return;
      const steps = path.slice(1).map((cell, index) => moveStep(path[index], cell));
      drive(steps, ["Replay run", "The " + steps.length + " moves the robot drove on its last run."]);
      return;
    }
    const route = planRoute();
    if (route.problem) { say("No preview yet", route.problem); return; }
    plan = route.cells;
    refresh();
    drive(route.steps, ["Preview run · A* plan", "A* found a " + route.moves + "-move route on your map after expanding " + route.expanded + " states. The real robot plans the same way, then re-plans whenever its LiDAR disagrees with the map."]);
  };

  function pick(event) {
    if (!draw(true)) return;
    const box = canvas.getBoundingClientRect();
    const x = Math.floor((event.clientX - box.left) / box.width * canvas.width);
    const y = Math.floor((1 - (event.clientY - box.top) / box.height) * canvas.height);
    const pixel = new Uint8Array(4);
    gl.readPixels(x, y, 1, 1, gl.RGBA, gl.UNSIGNED_BYTE, pixel);
    gl.bindFramebuffer(gl.FRAMEBUFFER, null);
    const id = pixel[3] ? pixel[0] + pixel[1] * 256 + pixel[2] * 65536 : 0;
    choose(id);
    // Clicking the robot on the maze puts the maze away and shows the robot alone.
    if (PARTS[id] && !solo && maze.columns) {
      choose(0);
      showOnly(true);
    }
  }

  // ---- Controls: drag to turn, wheel or buttons to zoom ----
  const still = matchMedia("(prefers-reduced-motion: reduce)").matches;
  let drag = null, idleUntil = 0, last = performance.now();
  const zoom = factor => {
    goal = null;
    view.distance = Math.min(farthest(), Math.max(260, view.distance * factor));
  };
  canvas.addEventListener("pointerdown", event => {
    drag = { x: event.clientX, y: event.clientY, moved: 0 };
    canvas.setPointerCapture(event.pointerId);
  });
  canvas.addEventListener("pointermove", event => {
    if (!drag) return;
    const dx = event.clientX - drag.x, dy = event.clientY - drag.y;
    drag.moved += Math.abs(dx) + Math.abs(dy);
    if (drag.moved > 4) goal = null;
    view.yaw += dx * 0.008;
    view.pitch = Math.min(1.5, Math.max(0.04, view.pitch + dy * 0.006));
    drag.x = event.clientX;
    drag.y = event.clientY;
  });
  canvas.addEventListener("pointerup", event => {
    if (drag && drag.moved <= 4) pick(event);
    drag = null;
    idleUntil = performance.now() + 4000;
  });
  canvas.addEventListener("pointercancel", () => { drag = null; });
  canvas.addEventListener("wheel", event => {
    event.preventDefault();
    zoom(Math.exp(event.deltaY * (event.ctrlKey ? 0.01 : 0.0015)));
  }, { passive: false });
  canvas.addEventListener("keydown", event => {
    const turn = { ArrowLeft: -0.15, ArrowRight: 0.15 }[event.key];
    if (turn) { goal = null; view.yaw += turn; }
    else if (event.key === "+" || event.key === "=") zoom(0.8);
    else if (event.key === "-") zoom(1.25);
    else return;
    event.preventDefault();
    idleUntil = performance.now() + 4000;
  });
  byId("zoom-in").onclick = () => zoom(0.75);
  byId("zoom-out").onclick = () => zoom(1 / 0.75);
  function showOnly(robotAlone) {
    solo = robotAlone;
    replay = null;
    restRobot();
    byId("scene-panel").classList.toggle("solo", solo);
    // Only robot parts stay chosen when the maze is put away, and the other way round.
    if (chosen === -1 || Boolean(PARTS[chosen]) !== solo) choose(0);
    byId("view-robot").classList.toggle("on", solo);
    byId("view-maze").classList.toggle("on", !solo);
    showDriveButton();
    lookAt(solo ? "robot" : "maze");
  }
  byId("view-robot").onclick = () => showOnly(true);
  byId("view-maze").onclick = () => showOnly(false);
  // ---- Keeping up with the page ----
  // app.js repaints these whenever the map changes; run.js announces a run.
  // A changed map also ends a drive and drops the previewed route.
  const stale = () => { dirty = true; plan = null; replay = null; };
  new MutationObserver(stale).observe(byId("grid"), { childList: true, subtree: true, attributes: true, attributeFilter: ["class"] });
  new MutationObserver(stale).observe(byId("heading"), { childList: true, characterData: true, subtree: true });
  byId("start-heading").addEventListener("change", stale);
  document.addEventListener("maze-run", event => { run = event.detail; stale(); });

  function refresh() {
    dirty = false;
    const before = maze.columns + "x" + maze.rows + (maze.found ? "r" : "");
    const built = buildMaze();
    gl.bindBuffer(gl.ARRAY_BUFFER, mazeBuffer);
    gl.bufferData(gl.ARRAY_BUFFER, built, gl.DYNAMIC_DRAW);
    mazeCount = built.length / 10;
    if (!replay) restRobot();
    byId("scene-panel").classList.toggle("has-maze", maze.columns > 0);
    showDriveButton();
    byId("view-maze").hidden = !maze.columns;
    // A new or removed maze changes what is worth looking at.
    if (before !== maze.columns + "x" + maze.rows + (maze.found ? "r" : "")) {
      choose(0);
      showOnly(!maze.columns);
    }
  }

  function frame(now) {
    const passed = Math.min(now - last, 100);
    last = now;
    if (dirty) refresh();
    if (replay) {
      // Work through the steps: moves glide between squares, photos hold still.
      replay.t += passed;
      while (replay.index < replay.steps.length && replay.t >= replay.steps[replay.index].ms) {
        replay.t -= replay.steps[replay.index].ms;
        replay.index++;
        const next = replay.steps[replay.index];
        if (next) say(...(next.note || replay.summary));
      }
      const current = replay.steps[replay.index];
      if (!current) {
        say(...replay.summary);
        replay = null;
        restRobot();
      } else {
        const along = replay.t / current.ms;
        robot = { x: current.ax + (current.bx - current.ax) * along, z: current.az + (current.bz - current.az) * along, angle: current.angle };
      }
    }
    if (goal) {
      const ease = still ? 1 : 1 - Math.exp(-passed / 180);
      view.yaw += (goal.yaw - view.yaw) * ease;
      view.pitch += (goal.pitch - view.pitch) * ease;
      view.distance += (goal.distance - view.distance) * ease;
      view.target = view.target.map((value, i) => value + (goal.target[i] - value) * ease);
      if (Math.abs(goal.distance - view.distance) < 1 && Math.abs(goal.yaw - view.yaw) < 0.002) goal = null;
    } else if (!still && !drag && solo && now > idleUntil) {
      view.yaw += passed * 0.00022; // a slow turn while the robot is shown alone
    }
    draw(false);
    requestAnimationFrame(frame);
  }
  choose(0);
  showOnly(true); // until a maze exists there is only the robot to show
  requestAnimationFrame(frame);
})();
