// =============================================================================
// demo_sim.js – a simulated robot for Demo mode (no ROS needed)
//
// It plays a whole mission in a random maze, either 3 m x 3 m (6 x 6 cells of
// 0.5 m, like layouts/three_exits_3m.txt) or 5 m x 5 m (10 x 10 cells, the
// size of the physical maze in proposal 2.3.6), and produces the SAME messages the real
// system publishes, in rosbridge's JSON format, through Store.ingest():
//
//   /map (OccupancyGrid built by ray-casting the LiDAR, like SLAM would),
//   /tf, /odom, /scan, /imu, /joint_states (4 mecanum wheels), /cmd_vel,
//   /battery_state, /camera/image_raw/compressed, /gcs/classification,
//   /explore/status, /explore/exits, /explore/frontier_states,
//   /delivery/objects, /delivery/exits, /delivery/plan, /delivery/plan_path,
//   /plan, /delivery/mission_status, /rosout
//
// So every panel of the GUI can be tried, and the views are tested on the
// same code path as the real robot. Mission (proposal 1.2 / Figure 1):
// explore every cell and find the 3 exits -> return to the entrance -> scan
// the 6 objects -> deliver them one at a time (capacity 1), farthest exit
// last -> done. The robotic arm is paused in the project, so PICK / PLACE are
// short simulated waits.
//
// It is a demo, not a physics simulator: the robot drives cell centre to cell
// centre with a simple turn-then-drive controller, but its wheels lag their
// commands like PID-controlled motors, it can hit walls when driven by hand,
// and the IMU shows the jolt.
// =============================================================================

import { bodyToWheels, wheelsToBody, WHEEL_KEYS } from './kinematics.js';

const CELL = 0.5;       // m, cell (corridor grid) size
let N = 6;              // cells per side, set by boot() from the chosen maze size:
                        // 3 m -> 6 x 6 cells, 5 m -> 10 x 10 cells (proposal 2.3.6)
const RES = 0.05;       // map resolution (m/cell), as slam_toolbox (proposal 2.3.1)
const MARGIN = 0.5;     // m of map around the maze
const ROBOT_R = 0.12;   // m, collision radius
const OFF = CELL / 2;   // map frame origin = centre of the start cell (0,0)

const CLASSES = [
  { cls: 'red_cube', shape: 'square', color: '#d33b3b', exit: 'exit_A' },
  { cls: 'blue_cylinder', shape: 'circle', color: '#2f6fd6', exit: 'exit_B' },
  { cls: 'green_prism', shape: 'triangle', color: '#2c9a3c', exit: 'exit_C' },
];

// ------------------------------------------------------------------ helpers
function rng(seed) {             // small deterministic PRNG (mulberry32)
  let a = seed >>> 0;
  return () => { a = (a + 0x6D2B79F5) >>> 0; let t = a; t = Math.imul(t ^ (t >>> 15), t | 1); t ^= t + Math.imul(t ^ (t >>> 7), t | 61); return ((t ^ (t >>> 14)) >>> 0) / 4294967296; };
}
const stamp = (t) => ({ sec: Math.floor(t), nanosec: Math.floor((t % 1) * 1e9) });
const quat = (yaw) => ({ x: 0, y: 0, z: Math.sin(yaw / 2), w: Math.cos(yaw / 2) });
const wrap = (a) => Math.atan2(Math.sin(a), Math.cos(a));
const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v));
const gauss = (r) => { let u = 0, v = 0; while (!u) u = r(); while (!v) v = r(); return Math.sqrt(-2 * Math.log(u)) * Math.cos(2 * Math.PI * v); };
const cellCenter = (i, j) => [i * CELL + OFF - OFF, j * CELL + OFF - OFF]; // = (i*0.5, j*0.5) in map frame
const cellOf = (x, y) => [Math.floor((x + OFF) / CELL), Math.floor((y + OFF) / CELL)];

export class DemoSim {
  constructor(cfg, store) {
    this.cfg = cfg;
    this.store = store;
    this.speed = 3;
    this.sizeM = 3;          // maze side in metres: 3 or 5 (the "Maze" switch in the demo bar)
    this.timer = null;
  }

  // ================================================================ lifecycle
  /** Build a new maze and start simulating (Demo mode on / "New maze"). */
  boot(seed = (Math.random() * 1e9) | 0) {
    this.halt();
    N = Math.round(this.sizeM / CELL);
    this.store.reset();
    this.store.s.conn = { ...this.store.s.conn, source: 'demo', status: 'connected', detail: 'simulated', url: 'demo', clockOffset: 0, rttMs: 4 };
    this.r = rng(seed);
    this.simT = 1.7e9;                       // simulated clock (s), used for stamps
    this.store.mclock = () => this.simT;     // mission timing in simulated seconds
    this._buildMaze();
    this._initRobot();
    this.known = new Int8Array(this.gw * this.gh).fill(-1);
    this.mapDirty = true;
    this.phase = 'idle';
    this.task = null;                        // current autonomy activity
    this.waitUntil = 0;
    this.accum = { pub: 0, scan: 0, map: 0, slow: 0, cam: 0 };
    this.bumpRequested = false;
    this._log(20, 'demo', `Demo ${this.sizeM} m x ${this.sizeM} m maze ready (${N} x ${N} cells, seed ${seed}). Mission starts automatically.`);
    this._publishStatic();
    let last = performance.now();
    this.timer = setInterval(() => {
      const t = performance.now();
      const real = Math.min(0.2, (t - last) / 1000); last = t;
      this._step(real);
    }, 50);
    // Start the mission by itself after a moment (a viewer may not know to press Start).
    this.autoStart = this.simT + 1.0;
  }
  /** Stop simulating (switching to Live). */
  halt() { if (this.timer) clearInterval(this.timer); this.timer = null; }

  // ================================================================ commands (same API as RosLink)
  async start() {
    const c = this.store.s.control; c.hold = false;
    if (this.phase === 'idle') { this._beginExploration(); return { ok: true, text: 'Mission started' }; }
    if (this.phase === 'done') return { ok: false, text: 'Mission finished: press "New maze" for another run' };
    return { ok: true, text: 'Already running' };
  }
  async resume() { this.store.s.control.hold = false; this._log(20, 'task_manager', 'Resumed by operator'); return { ok: true, text: 'Resumed' }; }
  async stop() {
    this.store.s.control.hold = true;
    this._log(30, 'task_manager', 'Controlled stop requested by the GCS: holding position');
    return { ok: true, text: 'Robot holding position' };
  }
  setEstop(on) { this.store.s.control.estop = on; this._log(on ? 30 : 20, 'gcs', on ? 'E-STOP engaged' : 'E-STOP released'); }
  setOverride(on) { this.store.s.control.override = on; if (!on) this.store.s.control.teleop = { vx: 0, vy: 0, wz: 0 }; }
  teleop(vx, vy, wz) { this.store.s.control.teleop = { vx, vy, wz }; }
  bump() { this.bumpRequested = true; }

  // ================================================================ maze
  _buildMaze() {
    const r = this.r;
    // v[i][j]: wall on the WEST side of cell (i, j), i = 0..N; h[i][j]: SOUTH side, j = 0..N
    const v = Array.from({ length: N + 1 }, () => Array(N).fill(true));
    const h = Array.from({ length: N }, () => Array(N + 1).fill(true));
    // recursive backtracker = a perfect maze
    const seen = Array.from({ length: N }, () => Array(N).fill(false));
    const stack = [[0, 0]]; seen[0][0] = true;
    while (stack.length) {
      const [i, j] = stack[stack.length - 1];
      const nb = [[1, 0], [-1, 0], [0, 1], [0, -1]].map(([di, dj]) => [i + di, j + dj, di, dj])
        .filter(([a, b]) => a >= 0 && b >= 0 && a < N && b < N && !seen[a][b]);
      if (!nb.length) { stack.pop(); continue; }
      const [a, b, di, dj] = nb[Math.floor(r() * nb.length)];
      if (di === 1) v[i + 1][j] = false; if (di === -1) v[i][j] = false;
      if (dj === 1) h[i][j + 1] = false; if (dj === -1) h[i][j] = false;
      seen[a][b] = true; stack.push([a, b]);
    }
    // a few loops (proposal 4.2: mazes with loops)
    for (let k = 0; k < 4; k++) {
      if (r() < 0.5) { const i = 1 + Math.floor(r() * (N - 1)), j = Math.floor(r() * N); v[i][j] = false; }
      else { const i = Math.floor(r() * N), j = 1 + Math.floor(r() * (N - 1)); h[i][j] = false; }
    }
    // three exits on the boundary, away from the entrance at (0, 0)
    const top = 1 + Math.floor(r() * (N - 1)), right = 1 + Math.floor(r() * (N - 2)), bottom = 2 + Math.floor(r() * (N - 2));
    h[top][N] = false; v[N][right] = false; h[bottom][0] = false;
    const ex = [
      { cell: [top, N - 1], open: [top * CELL, N * CELL - OFF], dir: [0, 1] },
      { cell: [N - 1, right], open: [N * CELL - OFF, right * CELL], dir: [1, 0] },
      { cell: [bottom, 0], open: [bottom * CELL, -OFF], dir: [0, -1] },
    ];
    // bin names are assigned at random to the openings (read from the signs)
    const names = ['exit_A', 'exit_B', 'exit_C'].sort(() => r() - 0.5);
    this.exits = ex.map((e, k) => ({ ...e, id: names[k], found: false }));
    this.v = v; this.h = h;

    // truth occupancy grid (map frame, 5 cm cells)
    this.gox = -OFF - MARGIN; this.goy = -OFF - MARGIN;
    this.gw = Math.round((N * CELL + 2 * MARGIN) / RES); this.gh = this.gw;
    this.truth = new Uint8Array(this.gw * this.gh);
    const mark = (x0, y0, x1, y1) => {
      for (let gx = Math.floor((x0 - this.gox) / RES); gx <= Math.floor((x1 - this.gox) / RES); gx++)
        for (let gy = Math.floor((y0 - this.goy) / RES); gy <= Math.floor((y1 - this.goy) / RES); gy++)
          if (gx >= 0 && gy >= 0 && gx < this.gw && gy < this.gh) this.truth[gy * this.gw + gx] = 1;
    };
    const t2 = RES * 0.4;
    for (let i = 0; i <= N; i++) for (let j = 0; j < N; j++) if (v[i][j]) {
      const x = i * CELL - OFF, y = j * CELL - OFF; mark(x - t2, y - t2, x + t2, y + CELL + t2);
    }
    for (let i = 0; i < N; i++) for (let j = 0; j <= N; j++) if (h[i][j]) {
      const x = i * CELL - OFF, y = j * CELL - OFF; mark(x - t2, y - t2, x + CELL + t2, y + t2);
    }
  }
  /** Can the robot move between neighbouring cells (no wall between them)? */
  _open(i, j, di, dj) {
    const a = i + di, b = j + dj;
    if (a < 0 || b < 0 || a >= N || b >= N) return false;
    if (di === 1) return !this.v[i + 1][j]; if (di === -1) return !this.v[i][j];
    if (dj === 1) return !this.h[i][j + 1]; return !this.h[i][j];
  }
  _bfs(from, to) {             // shortest cell path (list of [i, j]) over the true maze
    const key = (c) => c[0] * N + c[1];
    const prev = new Map([[key(from), null]]); const q = [from];
    while (q.length) {
      const c = q.shift();
      if (c[0] === to[0] && c[1] === to[1]) break;
      for (const [di, dj] of [[1, 0], [-1, 0], [0, 1], [0, -1]]) {
        if (!this._open(c[0], c[1], di, dj)) continue;
        const n = [c[0] + di, c[1] + dj];
        if (!prev.has(key(n))) { prev.set(key(n), c); q.push(n); }
      }
    }
    const path = []; let c = to;
    while (c) { path.unshift(c); c = prev.get(key(c)); }
    return path;
  }
  _occupied(x, y) {
    const gx = Math.floor((x - this.gox) / RES), gy = Math.floor((y - this.goy) / RES);
    if (gx < 0 || gy < 0 || gx >= this.gw || gy >= this.gh) return false;
    return this.truth[gy * this.gw + gx] === 1;
  }

  // ================================================================ robot state
  _initRobot() {
    this.x = 0; this.y = 0; this.yaw = 0;
    this.cmd = { vx: 0, vy: 0, wz: 0 };
    this.wheel = [0, 0, 0, 0]; this.wheelPos = [0, 0, 0, 0];
    this.vel = { vx: 0, vy: 0, wz: 0 }; this.prevVel = { vx: 0, vy: 0 };
    this.acc = { ax: 0, ay: 0 };
    this.spike = 0;
    this.battery = 12.45;
    this.route = []; this.routeIdx = 0; this.onArrive = null;
    this.waitThen = null; this.waitUntil = 0;
    this.visited = new Set();       // cells driven through (cleared for every new maze)
    this.objects = []; this.camObject = null; this.planId = 0;
  }

  // ================================================================ main loop
  _step(real) {
    const simDt = real * this.speed;
    const sub = Math.max(1, Math.ceil(simDt / 0.05));
    for (let k = 0; k < sub; k++) this._physics(simDt / sub);
    // publishing happens on the real clock, like sensor drivers would
    const A = this.accum;
    A.pub += real; A.scan += real; A.map += real; A.slow += real; A.cam += real;
    if (A.pub >= 0.05) { A.pub = 0; this._publishFast(); }
    if (A.scan >= 0.1) { A.scan = 0; this._publishScan(); }
    if (A.map >= 1.0) { A.map = 0; this._publishMap(); this._publishFrontiers(); }
    if (A.slow >= 1.0) { A.slow = 0; this._publishBattery(); }
    if (A.cam >= 0.25) { A.cam = 0; this._publishCamera(); }
  }

  _physics(dt) {
    this.simT += dt;
    const c = this.store.s.control;
    if (this.phase === 'idle' && this.autoStart && this.simT > this.autoStart) {
      this.autoStart = 0; this._beginExploration();
      this.store.emit('toast', { level: 'good', text: 'Demo: mission started (Explore & map)' });
    }
    // 1. what does the robot want to do?
    let cmd = { vx: 0, vy: 0, wz: 0 };
    if (c.estop) cmd = { vx: 0, vy: 0, wz: 0 };
    else if (c.override) cmd = { ...c.teleop };
    else if (!c.hold) cmd = this._autonomy(dt);
    this.cmd = cmd;

    // 2. wheels follow their commands with a lag (PID-controlled DC motors)
    const target = bodyToWheels(cmd.vx, cmd.vy, cmd.wz, this.cfg.robot);
    const a = Math.min(1, dt / 0.15);
    for (let i = 0; i < 4; i++) this.wheel[i] += a * (target[i] - this.wheel[i]);
    let v = wheelsToBody(this.wheel, this.cfg.robot);

    // 3. move, unless that would hit a wall
    const cs = Math.cos(this.yaw), sn = Math.sin(this.yaw);
    const nx = this.x + (v.vx * cs - v.vy * sn) * dt, ny = this.y + (v.vx * sn + v.vy * cs) * dt;
    let hit = false;
    for (let k = 0; k < 12 && !hit; k++) {
      const ang = k / 12 * 2 * Math.PI;
      if (this._occupied(nx + ROBOT_R * Math.cos(ang), ny + ROBOT_R * Math.sin(ang))) hit = true;
    }
    if (hit) {
      const sp = Math.hypot(v.vx, v.vy);
      // a new contact (not the robot still pushing against the same wall)
      if (sp > 0.03 && this.simT - (this.lastHitT || 0) > 2.0) {
        this.spike = Math.min(9, sp / 0.04);    // sudden stop: a big deceleration on the IMU
        this.spikeDir = Math.atan2(v.vy, v.vx);
        this._log(40, 'collision_monitor', `Wall contact at (${this.x.toFixed(2)}, ${this.y.toFixed(2)})`);
      }
      this.lastHitT = this.simT;
      this.wheel = [0, 0, 0, 0]; v = { vx: 0, vy: 0, wz: v.wz };
    } else { this.x = nx; this.y = ny; }
    this.yaw = wrap(this.yaw + v.wz * dt);
    for (let i = 0; i < 4; i++) this.wheelPos[i] += this.wheel[i] * dt;

    // 4. body acceleration for the IMU (+ centripetal), plus a requested bump
    const ax = (v.vx - this.prevVel.vx) / dt - v.vy * v.wz;
    const ay = (v.vy - this.prevVel.vy) / dt + v.vx * v.wz;
    this.acc = { ax: 0.7 * this.acc.ax + 0.3 * ax, ay: 0.7 * this.acc.ay + 0.3 * ay };
    if (this.bumpRequested) {
      this.bumpRequested = false;
      if (Math.hypot(cmd.vx, cmd.vy) > this.cfg.collision.min_cmd_speed) {
        this.spike = 7; this.spikeDir = Math.atan2(cmd.vy, cmd.vx);
        this._log(40, 'demo', 'Simulated bump injected');
      } else {
        this.store.emit('toast', { level: 'warning', text: 'Bump ignored: the robot must be driving for the collision check to apply' });
      }
    }
    this.prevVel = { vx: v.vx, vy: v.vy };
    this.vel = v;
    this.battery -= dt * (Math.hypot(v.vx, v.vy) > 0.02 || Math.abs(v.wz) > 0.05 ? 0.0011 : 0.0004);
  }

  // ================================================================ autonomy
  _beginExploration() {
    this.phase = 'exploring';
    // depth-first tour of every cell, like frontier exploration ends up doing
    const order = []; const seen = new Set();
    const dfs = (i, j) => {
      seen.add(i * N + j); order.push([i, j]);
      const dirs = [[1, 0], [0, 1], [-1, 0], [0, -1]].sort(() => this.r() - 0.5);
      for (const [di, dj] of dirs) if (this._open(i, j, di, dj) && !seen.has((i + di) * N + j + dj)) dfs(i + di, j + dj);
    };
    dfs(0, 0);
    this.tour = order.slice(1); this.tourIdx = 0;
    this._exploreStatus('exploration_started');
    this._log(20, 'explore_lite', 'Exploration started');
    this._mission('Exploring the maze (frontier exploration)');
    this.task = { kind: 'explore' };
  }
  _routeTo(cell, then) {
    const from = cellOf(this.x, this.y);
    const cells = this._bfs(from, cell);
    this.route = cells.slice(1).map(([i, j]) => cellCenter(i, j));
    if (!this.route.length) this.route = [cellCenter(...cell)];
    this.routeIdx = 0; this.onArrive = then;
    this._publishPath('nav_path', [[this.x, this.y], ...this.route]);
  }
  _autonomy(dt) {
    if (this.waitUntil > this.simT) return { vx: 0, vy: 0, wz: 0 };
    if (this.waitThen) { const f = this.waitThen; this.waitThen = null; f(); }
    if (this.route.length && this.routeIdx < this.route.length) return this._follow();
    if (this.onArrive) { const f = this.onArrive; this.onArrive = null; f(); return { vx: 0, vy: 0, wz: 0 }; }

    if (this.phase === 'exploring') {
      // next unexplored cell of the tour
      while (this.tourIdx < this.tour.length && this._visited(this.tour[this.tourIdx])) this.tourIdx++;
      if (this.tourIdx < this.tour.length) {
        const target = this.tour[this.tourIdx];
        this._routeTo(target, () => { this.tourIdx++; });
        if (this.tourIdx % 4 === 0) this._log(20, 'explore_lite', `Heading to frontier near (${cellCenter(...target).map((v) => v.toFixed(2)).join(', ')})`);
      } else {
        this._exploreStatus('exploration_complete');
        this._log(20, 'explore_lite', 'No frontiers left: exploration complete');
        this._exploreStatus('returning_to_origin');
        this._mission('Exploration complete: returning to the entrance');
        this.phase = 'returning';
        this._routeTo([0, 0], () => this._beginScanning());
      }
    }
    return { vx: 0, vy: 0, wz: 0 };
  }
  _visited(cell) { this.visited = this.visited || new Set(); return this.visited.has(cell[0] * N + cell[1]); }

  /** Turn toward the next waypoint, then drive (like Nav2's rotation shim + controller). */
  _follow() {
    const [tx, ty] = this.route[this.routeIdx];
    const dx = tx - this.x, dy = ty - this.y, d = Math.hypot(dx, dy);
    const c = cellOf(this.x, this.y); (this.visited = this.visited || new Set()).add(c[0] * N + c[1]);
    this._checkExits();
    if (d < 0.03) {
      this.routeIdx++;
      if (this.routeIdx >= this.route.length) { this.route = []; this._publishPath('nav_path', []); }
      return { vx: 0, vy: 0, wz: 0 };
    }
    const e = wrap(Math.atan2(dy, dx) - this.yaw);
    const cruise = this.cfg.robot.cruise_speed;
    if (Math.abs(e) > 0.35) return { vx: 0, vy: 0, wz: clamp(2.5 * e, -1.5, 1.5) };
    const last = this.routeIdx === this.route.length - 1;
    return { vx: Math.min(cruise, last ? 0.08 + d * 1.2 : cruise), vy: 0, wz: clamp(2.0 * e, -1.0, 1.0) };
  }
  _checkExits() {
    const c = cellOf(this.x, this.y);
    for (const e of this.exits) {
      if (e.found) continue;
      if (Math.abs(c[0] - e.cell[0]) + Math.abs(c[1] - e.cell[1]) <= 1) {
        e.found = true;
        this._log(20, 'explore_lite', `Exit detected at (${e.open[0].toFixed(2)}, ${e.open[1].toFixed(2)})`);
        this.store.emit('toast', { level: 'good', text: `Exit found (${this.exits.filter((x) => x.found).length}/3)` });
        this._publishExploreExits();
      }
    }
  }

  _beginScanning() {
    this._exploreStatus('returned_to_origin');
    this.phase = 'scanning';
    this._mission('At the entrance: scanning the objects with the camera');
    // 6 objects waiting at the entrance, 2 of each class, in random order
    const classes = [0, 0, 1, 1, 2, 2].sort(() => this.r() - 0.5);
    this.objects = classes.map((k, n) => ({
      id: `obj_${n + 1}`, k, object_class: CLASSES[k].cls, exit_id: CLASSES[k].exit,
      x: -0.17, y: -0.15 + n * 0.06, state: 0,
    }));
    this.scanIdx = 0;
    const next = () => {
      if (this.scanIdx >= this.objects.length) {
        this._publishObjects(); this._publishDeliveryExits();
        this._log(20, 'task_manager', `All ${this.objects.length} objects classified; asking the global planner for a plan`);
        this.phase = 'delivering';
        this._nextTrip();
        return;
      }
      const o = this.objects[this.scanIdx];
      this.camObject = o;
      this._log(20, 'gcs_classifier', `${o.id}: ${o.object_class} -> ${o.exit_id} (5/5 consistent frames)`);
      this.scanIdx++;
      this.waitUntil = this.simT + 2.0; this.waitThen = next;
    };
    next();
  }

  // ---------------------------------------------------------------- delivery (capacity 1)
  _exitById(id) { return this.exits.find((e) => e.id === id); }
  _legTime(a, b) {           // estimated drive time between two cells (s), as the global planner would
    const p = this._bfs(a, b); let turns = 0;
    for (let i = 2; i < p.length; i++) {
      const d1 = [p[i - 1][0] - p[i - 2][0], p[i - 1][1] - p[i - 2][1]], d2 = [p[i][0] - p[i - 1][0], p[i][1] - p[i - 1][1]];
      if (d1[0] !== d2[0] || d1[1] !== d2[1]) turns++;
    }
    const dist = (p.length - 1) * CELL;
    return { dist, time: dist / this.cfg.robot.cruise_speed + turns * 1.6 + 0.6, path: p };
  }
  _plan() {
    const open = this.objects.filter((o) => o.state === 0 || o.state === 1);
    // with every object at the entrance and capacity 1, the optimum delivers to
    // the exit farthest from the entrance LAST (see the global planner guide)
    const far = (o) => this._legTime([0, 0], this._exitById(o.exit_id).cell).time;
    open.sort((a, b) => (a.state === 1 ? -1 : b.state === 1 ? 1 : far(a) - far(b)));
    const steps = []; let t0 = 0, dist = 0; const pathPts = [];
    let here = cellOf(this.x, this.y);
    open.forEach((o, trip) => {
      const e = this._exitById(o.exit_id);
      const toPick = this._legTime(here, [0, 0]);
      const push = (action, extra, d, dur, cellTo) => {
        const [x, y] = cellTo ? cellCenter(...cellTo) : [this.x, this.y];
        steps.push({ action, trip, object_id: extra.o || '', exit_id: extra.e || '', distance: d, duration: dur, start_time: t0,
          target: { position: { x, y, z: 0 }, orientation: quat(0) } });
        t0 += dur; dist += d;
      };
      if (o.state === 0) {
        push(0, { o: o.id }, toPick.dist, toPick.time, [0, 0]);
        push(1, { o: o.id }, 0, 4, [0, 0]);
        toPick.path.forEach((c) => pathPts.push(cellCenter(...c)));
        here = [0, 0];
      }
      const toExit = this._legTime(here, e.cell);
      push(2, { e: e.id }, toExit.dist, toExit.time, e.cell);
      push(3, { o: o.id, e: e.id }, 0, 3, e.cell);
      toExit.path.forEach((c) => pathPts.push(cellCenter(...c)));
      here = e.cell;
    });
    this.planId = (this.planId || 0) + 1;
    const msg = {
      header: { stamp: stamp(this.simT), frame_id: 'map' }, plan_id: this.planId,
      status: open.length ? 0 : 2, message: open.length ? `${open.length} object(s), ${open.length} trip(s)` : 'Nothing left to deliver',
      solver: 'exact', capacity: 1, total_time: t0, total_distance: dist, planning_time: 0.004 + this.r() * 0.01,
      steps, unplanned_object_ids: [], unplanned_reasons: [],
    };
    this.store.ingest('delivery_plan', msg);
    this._publishPath('plan_path', pathPts);
    return open;
  }
  _nextTrip() {
    const open = this._plan();
    if (!open.length) {
      this.phase = 'done';
      this._mission('All objects delivered: mission complete');
      this._log(20, 'task_manager', 'Mission complete');
      this.store.emit('toast', { level: 'good', text: 'Mission complete: all objects delivered' });
      this._publishPath('nav_path', []);
      return;
    }
    const o = open[0];
    const e = this._exitById(o.exit_id);
    const total = this.objects.length, n = this.objects.filter((x) => x.state === 2).length + 1;
    const carry = () => {
      this._mission(`Trip ${n}/${total}: carrying ${o.id} (${o.object_class}) to ${e.id}`);
      this._routeTo(e.cell, () => {
        // face the exit opening and "place" (arm paused in the project: simulated)
        this._mission(`Trip ${n}/${total}: dropping ${o.id} at ${e.id}`);
        this.waitUntil = this.simT + 3; this.waitThen = () => {
          o.state = 2; o.x = e.open[0] + e.dir[0] * 0.12 + (this.r() - 0.5) * 0.08; o.y = e.open[1] + e.dir[1] * 0.12 + (this.r() - 0.5) * 0.08;
          this._publishObjects();
          this._log(20, 'task_manager', `${o.id} delivered to ${e.id}`);
          const more = this.objects.some((x) => x.state === 0);
          if (more) { this._mission(`Returning to the entrance for the next object`); this._routeTo([0, 0], () => this._nextTrip()); }
          else this._nextTrip();
        };
      });
    };
    if (o.state === 1) { carry(); return; }
    this._mission(`Trip ${n}/${total}: picking up ${o.id} (${o.object_class})`);
    this._routeTo([0, 0], () => {
      this.camObject = o;
      this.waitUntil = this.simT + 4; this.waitThen = () => { o.state = 1; this._publishObjects(); carry(); };
    });
  }

  // ================================================================ publishing (rosbridge-shaped JSON)
  _hdr(frame) { return { stamp: stamp(Date.now() / 1000 - 0.02 - Math.random() * 0.03), frame_id: frame }; }
  _ing(key, msg) { this.store.ingest(key, msg); }

  _publishStatic() {
    this._ing('tf_static', { transforms: [
      { header: this._hdr('base_link'), child_frame_id: 'laser', transform: { translation: { x: 0.05, y: 0, z: 0.15 }, rotation: quat(0) } },
      { header: this._hdr('base_link'), child_frame_id: 'imu_link', transform: { translation: { x: 0, y: 0, z: 0.05 }, rotation: quat(0) } },
    ] });
    this._exploreStatus('');
  }
  _publishFast() {
    const q = quat(this.yaw), v = this.vel;
    this._ing('tf', { transforms: [
      { header: this._hdr('map'), child_frame_id: 'odom', transform: { translation: { x: 0, y: 0, z: 0 }, rotation: quat(0) } },
      { header: this._hdr('odom'), child_frame_id: 'base_link', transform: { translation: { x: this.x, y: this.y, z: 0 }, rotation: q } },
    ] });
    this._ing('odom', { header: this._hdr('odom'), child_frame_id: 'base_link',
      pose: { pose: { position: { x: this.x, y: this.y, z: 0 }, orientation: q } },
      twist: { twist: { linear: { x: v.vx, y: v.vy, z: 0 }, angular: { x: 0, y: 0, z: v.wz } } } });
    this._ing('cmd_vel', { linear: { x: this.cmd.vx, y: this.cmd.vy, z: 0 }, angular: { x: 0, y: 0, z: this.cmd.wz } });
    const names = WHEEL_KEYS.map((k) => this.cfg.robot.wheel_joints[k]);
    this._ing('joint_states', { header: this._hdr(''), name: names, position: this.wheelPos.slice(),
      velocity: this.wheel.map((w) => (Math.abs(w) > 1e-3 ? w + gauss(this.r) * 0.06 : 0)), effort: [] });
    // IMU: gravity on z, body acceleration (+ any collision spike) on x/y
    let ax = this.acc.ax, ay = this.acc.ay;
    if (this.spike > 0.2) { ax -= this.spike * Math.cos(this.spikeDir); ay -= this.spike * Math.sin(this.spikeDir); this.spike *= 0.35; } else this.spike = 0;
    this._ing('imu', { header: this._hdr('imu_link'), orientation: q, orientation_covariance: [0.01, 0, 0, 0, 0.01, 0, 0, 0, 0.01],
      angular_velocity: { x: gauss(this.r) * 0.005, y: gauss(this.r) * 0.005, z: v.wz + gauss(this.r) * 0.01 },
      linear_acceleration: { x: ax + gauss(this.r) * 0.04, y: ay + gauss(this.r) * 0.04, z: 9.81 + gauss(this.r) * 0.04 } });
  }

  /** 360-beam LiDAR by ray-casting the true maze; also reveals the map (SLAM stand-in). */
  _publishScan() {
    const n = 360, inc = 2 * Math.PI / n, ranges = new Array(n), maxR = 12.0;
    const step = RES / 2;
    const reveal = (gx, gy, val) => {
      if (gx < 0 || gy < 0 || gx >= this.gw || gy >= this.gh) return;
      const i = gy * this.gw + gx;
      if (val === 100 || this.known[i] !== 100) this.known[i] = val;
    };
    for (let k = 0; k < n; k++) {
      const a = this.yaw - Math.PI + k * inc, ca = Math.cos(a), sa = Math.sin(a);
      let r = 0, hit = false;
      while (r < 4.5) {
        const px = this.x + ca * r, py = this.y + sa * r;
        const gx = Math.floor((px - this.gox) / RES), gy = Math.floor((py - this.goy) / RES);
        if (gx < 0 || gy < 0 || gx >= this.gw || gy >= this.gh) break;
        if (this.truth[gy * this.gw + gx]) { reveal(gx, gy, 100); hit = true; break; }
        if (r < 3.5) reveal(gx, gy, 0);
        r += step;
      }
      ranges[k] = hit ? r + gauss(this.r) * 0.008 : null;   // null = inf (no return), as rosbridge sends it
    }
    this._ing('scan', { header: this._hdr('laser'), angle_min: -Math.PI, angle_max: Math.PI - inc, angle_increment: inc,
      time_increment: 0, scan_time: 0.1, range_min: 0.05, range_max: maxR, ranges, intensities: [] });
  }
  _publishMap() {
    this._ing('map', { header: this._hdr('map'),
      info: { resolution: RES, width: this.gw, height: this.gh,
        origin: { position: { x: this.gox, y: this.goy, z: 0 }, orientation: quat(0) } },
      data: Int8Array.from(this.known) });
  }
  /** Frontiers: known-free cells next to unknown ones, grouped. Outside the maze = exit frontiers. */
  _publishFrontiers() {
    const W = this.gw, H = this.gh, K = this.known;
    const inMaze = (gx, gy) => { const x = this.gox + (gx + 0.5) * RES, y = this.goy + (gy + 0.5) * RES; return x > -OFF && y > -OFF && x < N * CELL - OFF && y < N * CELL - OFF; };
    const isF = new Uint8Array(W * H);
    for (let gy = 1; gy < H - 1; gy++) for (let gx = 1; gx < W - 1; gx++) {
      const i = gy * W + gx;
      if (K[i] !== 0) continue;
      if (K[i - 1] === -1 || K[i + 1] === -1 || K[i - W] === -1 || K[i + W] === -1) isF[i] = 1;
    }
    const seen = new Uint8Array(W * H), out = [];
    for (let i = 0; i < W * H; i++) {
      if (!isF[i] || seen[i]) continue;
      const q = [i], pts = []; seen[i] = 1;
      while (q.length) {
        const c = q.pop(); pts.push(c);
        const cx = c % W, cy = (c / W) | 0;
        for (let dy = -1; dy <= 1; dy++) for (let dx = -1; dx <= 1; dx++) {
          const n = (cy + dy) * W + cx + dx;
          if (n >= 0 && n < W * H && isF[n] && !seen[n]) { seen[n] = 1; q.push(n); }
        }
      }
      if (pts.length < 3) continue;
      const P = pts.map((c) => ({ x: this.gox + ((c % W) + 0.5) * RES, y: this.goy + (((c / W) | 0) + 0.5) * RES, z: 0 }));
      const cx = P.reduce((a, p) => a + p.x, 0) / P.length, cy = P.reduce((a, p) => a + p.y, 0) / P.length;
      const gx = Math.floor((cx - this.gox) / RES), gy = Math.floor((cy - this.goy) / RES);
      out.push({ centroid: { x: cx, y: cy, z: 0 }, points: P, state: inMaze(gx, gy) ? 0 : 2 });
    }
    this._ing('frontiers', { header: this._hdr('map'), frontiers: this.phase === 'exploring' ? out : out.filter((f) => f.state === 2) });
  }
  _publishExploreExits() {
    this._ing('explore_exits', { header: this._hdr('map'), frontiers: this.exits.filter((e) => e.found)
      .map((e) => ({ centroid: { x: e.open[0], y: e.open[1], z: 0 }, points: [], state: 2 })) });
  }
  _publishDeliveryExits() {
    this._ing('delivery_exits', { header: this._hdr('map'), exits: this.exits.map((e) => ({ id: e.id,
      pose: { position: { x: e.open[0], y: e.open[1], z: 0 }, orientation: quat(Math.atan2(e.dir[1], e.dir[0])) } })) });
  }
  _publishObjects() {
    this._ing('delivery_objects', { header: this._hdr('map'), objects: this.objects.map((o) => ({
      id: o.id, object_class: o.object_class, exit_id: o.exit_id, state: o.state,
      pose: { position: { x: o.state === 1 ? this.x : o.x, y: o.state === 1 ? this.y : o.y, z: 0 }, orientation: quat(0) } })) });
  }
  _publishPath(key, pts) {
    this._ing(key, { header: this._hdr('map'), poses: pts.map(([x, y]) => ({ header: this._hdr('map'), pose: { position: { x, y, z: 0 }, orientation: quat(0) } })) });
  }
  _publishBattery() {
    const v = this.battery + gauss(this.r) * 0.01;
    const moving = Math.hypot(this.vel.vx, this.vel.vy) > 0.02;
    this._ing('battery', { header: this._hdr('battery'), voltage: v, current: -(1.3 + (moving ? 2.4 : 0)), charge: NaN,
      capacity: 5.2, design_capacity: 5.2, percentage: NaN, power_supply_status: 2, power_supply_health: 1,
      power_supply_technology: 3, present: true, cell_voltage: [v / 3 + 0.01, v / 3 - 0.005, v / 3 - 0.005], location: 'main', serial_number: '' });
    if (this.objects.some((o) => o.state === 1)) this._publishObjects();   // carried object moves with the robot
  }
  _exploreStatus(s) { if (s) this._ing('explore_status', { status: s }); }
  _mission(text) { this._ing('mission_status', { data: text }); }
  _log(level, name, msg) { this._ing('rosout', { stamp: stamp(Date.now() / 1000), level, name, msg, file: '', function: '', line: 0 }); }

  /** Draw what the gripper camera would see and send it as a JPEG, like camera_ros. */
  _publishCamera() {
    if (!this.cam) { this.cam = document.createElement('canvas'); this.cam.width = 320; this.cam.height = 240; }
    const W = 320, H = 240, g = this.cam.getContext('2d');
    const sc = this.store.s.scan;
    const front = sc && Number.isFinite(sc.sector.front) ? sc.sector.front : 3;
    const showObj = (this.phase === 'scanning' || (this.phase === 'delivering' && this.waitUntil > this.simT && this.camObject && this.camObject.state === 0)) && this.camObject;
    // floor and wall (camera tilted down, proposal 2.3.4)
    const horizon = 70;
    const sky = g.createLinearGradient(0, 0, 0, horizon); sky.addColorStop(0, '#c9c4b8'); sky.addColorStop(1, '#b4ae9f');
    g.fillStyle = sky; g.fillRect(0, 0, W, horizon);
    const floor = g.createLinearGradient(0, horizon, 0, H); floor.addColorStop(0, '#6f6a62'); floor.addColorStop(1, '#8d877d');
    g.fillStyle = floor; g.fillRect(0, horizon, W, H - horizon);
    const wallH = clamp(160 / Math.max(0.15, front), 10, 200);
    g.fillStyle = '#d9d3c4'; g.fillRect(0, horizon - wallH * 0.3, W, wallH * 0.3 + Math.min(wallH * 0.5, 120));
    g.fillStyle = 'rgba(0,0,0,0.12)'; g.fillRect(0, horizon + Math.min(wallH * 0.5, 120) - 3, W, 3);
    let cls = null;
    if (showObj) {
      const o = this.camObject, C = CLASSES[o.k];
      const cx = W / 2 + Math.sin(this.simT * 1.3) * 18, cy = 165 + Math.cos(this.simT) * 4, s = 34;
      g.fillStyle = 'rgba(0,0,0,0.25)'; g.beginPath(); g.ellipse(cx + 4, cy + s * 0.9, s * 1.1, 8, 0, 0, 7); g.fill();
      g.fillStyle = C.color; g.beginPath();
      let contour;
      if (C.shape === 'square') { g.rect(cx - s, cy - s, 2 * s, 2 * s); contour = [[cx - s, cy - s], [cx + s, cy - s], [cx + s, cy + s], [cx - s, cy + s]]; }
      else if (C.shape === 'circle') { g.arc(cx, cy, s, 0, 7); contour = Array.from({ length: 16 }, (_, i) => [cx + s * Math.cos(i / 16 * 6.283), cy + s * Math.sin(i / 16 * 6.283)]); }
      else { g.moveTo(cx, cy - s); g.lineTo(cx + s, cy + s); g.lineTo(cx - s, cy + s); g.closePath(); contour = [[cx, cy - s], [cx + s, cy + s], [cx - s, cy + s]]; }
      g.fill();
      cls = { object_id: o.id, object_class: o.object_class, exit_id: o.exit_id, shape: C.shape, color: C.cls.split('_')[0],
        confidence: 0.9 + this.r() * 0.09, consistent_frames: 5, image_width: W, image_height: H,
        bbox: [cx - s, cy - s, 2 * s, 2 * s], contour, size_cm: 5.0 };
    }
    // a little sensor noise
    g.fillStyle = 'rgba(255,255,255,0.03)';
    for (let i = 0; i < 60; i++) g.fillRect(this.r() * W, this.r() * H, 1, 1);
    const url = this.cam.toDataURL('image/jpeg', 0.75);
    this._ing('camera', { header: this._hdr('camera_link'), format: 'jpeg', data: url.split(',')[1] });
    if (cls) this._ing('classification', { data: JSON.stringify(cls) });
  }
}
