// =============================================================================
// store.js – the GUI's data model
//
// Every message, whether it comes from ROS 2 (ros_link.js) or from the demo
// simulator (demo_sim.js), goes through Store.ingest(key, msg). `key` is the
// topic's key in config.topics (e.g. 'scan'), `msg` is the message as plain
// JSON, exactly as rosbridge delivers it. The views never look at messages;
// they only read the tidy state built here. That keeps the views simple and
// means the demo and the real robot exercise exactly the same code.
//
//   ROS 2 --rosbridge--> RosLink --\
//                                   >-- Store.ingest --> state --> views (render 10x/s)
//   DemoSim ------------------------/
//
// The store also derives things no single topic says directly: the robot's
// pose in the map (by chaining TF frames), the mission phase, delivery timing
// (first vs later deliveries, proposal 2.7), possible collisions from the IMU
// (proposal 2.3.1) and the list of faults shown on the Overview.
// =============================================================================

import { bodyToWheels, yawFromQuat, rpyFromQuat, compose, WHEEL_KEYS } from './kinematics.js';
import { ESSENTIAL_TOPICS, EVENT_TOPICS, FRIENDLY } from './config.js';

export const OBJ = { WAITING: 0, CARRIED: 1, DELIVERED: 2, FAILED: 3 };
export const OBJ_NAME = ['Waiting', 'Carried', 'Delivered', 'Failed'];
export const STEP_NAME = ['Drive to object', 'Pick up', 'Drive to exit', 'Drop off'];
export const PLAN_STATUS = ['OK', 'PARTIAL', 'NOTHING_TO_DO', 'NO_PLAN'];
const LOG_LEVEL = { 10: 'DEBUG', 20: 'INFO', 30: 'WARN', 40: 'ERROR', 50: 'FATAL' };

/** Wall-clock seconds. Everything in the store is timed with this. */
export const now = () => Date.now() / 1000;
const stampSec = (s) => (s ? (s.sec ?? s.secs ?? 0) + (s.nanosec ?? s.nsecs ?? 0) * 1e-9 : 0);
const strip = (f) => (f || '').replace(/^\//, '');

// ----------------------------------------------------------------------------
// TimeSeries: a fixed-length history used by the charts.
// ----------------------------------------------------------------------------
export class TimeSeries {
  constructor(maxAgeS = 120, maxLen = 4000) { this.t = []; this.v = []; this.maxAge = maxAgeS; this.maxLen = maxLen; }
  push(t, v) {
    if (!Number.isFinite(v)) return;
    this.t.push(t); this.v.push(v);
    const cut = t - this.maxAge;
    let i = 0;
    while (i < this.t.length && (this.t[i] < cut || this.t.length - i > this.maxLen)) i++;
    if (i) { this.t.splice(0, i); this.v.splice(0, i); }
  }
  last() { return this.v.length ? this.v[this.v.length - 1] : NaN; }
  clear() { this.t.length = 0; this.v.length = 0; }
}

export class Store {
  constructor(cfg) {
    this.cfg = cfg;
    this.listeners = new Map();
    // Clock for mission timing (elapsed time, delivery times). Wall time for
    // the real robot; the demo replaces it with simulated time so that a run
    // at 20x speed still reports realistic mission durations.
    this.mclock = now;
    this.reset();
  }

  // --------------------------------------------------------------- events
  on(ev, fn) { (this.listeners.get(ev) || this.listeners.set(ev, []).get(ev)).push(fn); }
  emit(ev, data) { (this.listeners.get(ev) || []).forEach((fn) => fn(data)); }

  /** Clear everything (new connection or new demo maze). */
  reset() {
    const H = () => new TimeSeries();
    this.s = {
      conn: { source: 'demo', status: 'idle', detail: '', url: '', clockOffset: 0, rttMs: NaN, connectedAt: 0 },
      topics: {},              // key -> stats (see _stat)
      map: null, costmap: null, // {w, h, res, ox, oy, data:Int8Array, version, stamp}
      tf: new Map(),           // child -> {parent, x, y, yaw, static}
      pose: null,              // {x, y, yaw, source, t}
      trail: [],               // [[x, y], ...] the path the robot has driven
      odom: null,              // {x, y, yaw, vx, vy, wz, t}
      scan: null,              // LaserScan (+ derived sectors)
      imu: null,               // {roll, pitch, yaw, ax, ay, az, gx, gy, gz, hasOrientation, t}
      wheels: { measured: {}, commanded: {}, position: {}, extra: {}, hasMeasured: false, t: 0 },
      cmd: { vx: 0, vy: 0, wz: 0, t: 0 },
      battery: null,
      camera: null,            // {url, t, frames, fps}
      classification: null,    // parsed JSON from the GCS classifier
      explore: { status: '', t: 0, history: [] },
      exploreExits: [],        // [{x, y}]
      frontiers: [],           // [{x, y, size, state}]
      objects: [],             // DeliveryObject[] with .x .y
      exits: [],               // ExitBin[] with .x .y
      plan: null,              // DeliveryPlan
      planPath: [], navPath: [],
      mission: {
        status: '', statusT: 0, phase: 'idle', start: 0, end: 0,
        deliveries: [],        // [{id, exit_id, t}] in delivery order
        activity: [],          // [{t, text}] recent task-manager messages
      },
      collisions: [],          // [{t, source, detail}]
      logs: [],                // rosout
      faults: [],
      control: { estop: false, hold: false, override: false, teleop: { vx: 0, vy: 0, wz: 0 } },
      hist: {
        wheelMeas: Object.fromEntries(WHEEL_KEYS.map((k) => [k, H()])),
        wheelCmd: Object.fromEntries(WHEEL_KEYS.map((k) => [k, H()])),
        vx: H(), vy: H(), wz: H(),
        ax: H(), ay: H(), az: H(), gz: H(), yaw: H(), decel: H(),
        front: H(), left: H(), right: H(), back: H(),
        battV: new TimeSeries(3600, 4000),
        latency: H(),
      },
    };
    this._prevObjState = new Map();
    this._lastCollisionT = 0;
    this.emit('reset');
  }

  // --------------------------------------------------------------- topic statistics
  _stat(key) {
    let st = this.s.topics[key];
    if (!st) {
      const t = this.cfg.topics[key] || {};
      st = this.s.topics[key] = { key, name: t.name || key, type: t.type || '', count: 0, lastRx: 0, rx: [], hz: 0, latencyMs: NaN, last: null };
    }
    return st;
  }

  /**
   * Record one message. Called by RosLink and DemoSim.
   * @param {string} key   config.topics key, e.g. 'scan'
   * @param {object} msg   message as JSON (rosbridge format)
   */
  ingest(key, msg) {
    const t = now();
    const st = this._stat(key);
    st.count++; st.lastRx = t; st.rx.push(t);
    if (st.rx.length > 200) st.rx.shift();
    // Latency (NFR-7): receive time vs the message's own timestamp, corrected
    // for the clock difference between this computer and ROS (see RosLink.syncClock).
    const stamp = msg && msg.header ? stampSec(msg.header.stamp) : 0;
    if (stamp > 0) {
      const lat = (t + this.s.conn.clockOffset - stamp) * 1000;
      if (lat > -2000 && lat < 60000) {
        st.latencyMs = Number.isFinite(st.latencyMs) ? 0.8 * st.latencyMs + 0.2 * lat : lat;
        if (key === 'scan' || key === 'odom' || key === 'imu') this.s.hist.latency.push(t, lat);
      }
    }
    // Keep the raw message for Developer mode (large arrays summarised).
    st.last = summarise(msg);

    const h = this['_on_' + key];
    if (h) {
      try { h.call(this, msg, t); } catch (e) { console.warn('ingest', key, e); }
    }
  }

  // --------------------------------------------------------------- map + TF + pose
  _grid(msg, t) {
    const info = msg.info;
    const o = info.origin;
    let data = msg.data;
    if (typeof data === 'string') {               // base64 (cbor/png compression) -> bytes
      const bin = atob(data); const a = new Int8Array(bin.length);
      for (let i = 0; i < bin.length; i++) a[i] = bin.charCodeAt(i);
      data = a;
    } else if (!(data instanceof Int8Array)) data = Int8Array.from(data);
    return {
      w: info.width, h: info.height, res: info.resolution,
      ox: o.position.x, oy: o.position.y, oyaw: yawFromQuat(o.orientation),
      data, t, version: (Math.random() * 1e9) | 0,
    };
  }
  _on_map(msg, t) {
    this.s.map = this._grid(msg, t);
    const d = this.s.map.data; let free = 0, occ = 0, unk = 0;
    for (let i = 0; i < d.length; i++) { const v = d[i]; if (v < 0) unk++; else if (v >= 65) occ++; else free++; }
    this.s.map.counts = { free, occ, unk };
  }
  _on_costmap(msg, t) { this.s.costmap = this._grid(msg, t); }

  _on_tf(msg, t, isStatic = false) {
    for (const tr of msg.transforms || []) {
      const p = tr.transform.translation, q = tr.transform.rotation;
      this.s.tf.set(strip(tr.child_frame_id), {
        parent: strip(tr.header.frame_id), x: p.x, y: p.y, yaw: yawFromQuat(q), static: isStatic, t,
      });
    }
    this._updatePoseFromTf(t);
  }
  _on_tf_static(msg, t) { this._on_tf(msg, t, true); }

  /** Chain base_link -> ... -> map through the TF tree (2D). */
  _lookup(target, source) {
    let p = { x: 0, y: 0, yaw: 0 }; let f = source;
    for (let i = 0; i < 10 && f !== target; i++) {
      const tr = this.s.tf.get(f);
      if (!tr) return null;
      p = compose(tr, p);
      f = tr.parent;
    }
    return f === target ? p : null;
  }
  _updatePoseFromTf(t) {
    const r = this.cfg.robot;
    const p = this._lookup(r.map_frame, r.base_frame);
    if (p) this._setPose(p.x, p.y, p.yaw, 'TF map→base_link', t);
  }
  _setPose(x, y, yaw, source, t) {
    this.s.pose = { x, y, yaw, source, t };
    const tr = this.s.trail, last = tr[tr.length - 1];
    if (!last || Math.hypot(last[0] - x, last[1] - y) > 0.03) {
      tr.push([x, y]);
      if (tr.length > 6000) tr.splice(0, tr.length - 6000);
    }
  }

  _on_odom(msg, t) {
    const p = msg.pose.pose, tw = msg.twist.twist;
    this.s.odom = { x: p.position.x, y: p.position.y, yaw: yawFromQuat(p.orientation),
      vx: tw.linear.x, vy: tw.linear.y, wz: tw.angular.z, t };
    const H = this.s.hist;
    H.vx.push(t, tw.linear.x); H.vy.push(t, tw.linear.y); H.wz.push(t, tw.angular.z);
    // Fallback when there is no map->base_link TF (e.g. SLAM not running):
    // draw the robot at its odometry pose.
    const tfPose = this.s.pose && this.s.pose.source.startsWith('TF') && t - this.s.pose.t < 1.0;
    if (!tfPose) {
      const viaTf = this._lookup(this.cfg.robot.map_frame, strip(msg.header.frame_id));
      const base = { x: p.position.x, y: p.position.y, yaw: this.s.odom.yaw };
      const m = viaTf ? compose(viaTf, base) : base;
      this._setPose(m.x, m.y, m.yaw, viaTf ? 'odom + TF' : 'odom only (no map frame)', t);
    }
  }

  // --------------------------------------------------------------- sensors
  _on_scan(msg, t) {
    // rosbridge sends +/-inf and NaN as null
    const ranges = (msg.ranges || []).map((r) => (r === null ? Infinity : r));
    const sc = { ...msg, ranges, t };
    // Closest return in four 90° sectors (robot frame: 0 = front, + = left)
    const sector = { front: Infinity, left: Infinity, back: Infinity, right: Infinity };
    let valid = 0, minR = Infinity, minA = 0;
    for (let i = 0; i < ranges.length; i++) {
      const r = ranges[i];
      if (!(r >= msg.range_min && r <= msg.range_max)) continue;
      valid++;
      let a = msg.angle_min + i * msg.angle_increment;
      a = Math.atan2(Math.sin(a), Math.cos(a));
      const deg = a * 180 / Math.PI;
      const k = Math.abs(deg) <= 45 ? 'front' : Math.abs(deg) >= 135 ? 'back' : deg > 0 ? 'left' : 'right';
      if (r < sector[k]) sector[k] = r;
      if (r < minR) { minR = r; minA = a; }
    }
    sc.sector = sector; sc.valid = valid; sc.minR = minR; sc.minA = minA;
    this.s.scan = sc;
    const H = this.s.hist;
    for (const k of ['front', 'left', 'right', 'back']) if (Number.isFinite(sector[k])) H[k].push(t, sector[k]);
  }

  _on_imu(msg, t) {
    const q = msg.orientation;
    const hasOri = !(msg.orientation_covariance && msg.orientation_covariance[0] === -1) &&
      (q.x || q.y || q.z || q.w);
    const rpy = hasOri ? rpyFromQuat(q) : { roll: NaN, pitch: NaN, yaw: NaN };
    const a = msg.linear_acceleration, g = msg.angular_velocity;
    this.s.imu = { ...rpy, ax: a.x, ay: a.y, az: a.z, gx: g.x, gy: g.y, gz: g.z, hasOrientation: !!hasOri, t };
    const H = this.s.hist;
    H.ax.push(t, a.x); H.ay.push(t, a.y); H.az.push(t, a.z); H.gz.push(t, g.z);
    if (hasOri) H.yaw.push(t, rpy.yaw * 180 / Math.PI);

    // Collision check (proposal 2.3.1): deceleration along the commanded
    // direction of travel, while the robot is being told to move.
    const c = this.s.cmd, cs = Math.hypot(c.vx, c.vy);
    let decel = 0;
    if (cs > this.cfg.collision.min_cmd_speed && t - c.t < 1.0) {
      decel = -(a.x * c.vx + a.y * c.vy) / cs;
    }
    H.decel.push(t, Math.max(0, decel));
    if (decel > this.cfg.collision.decel_threshold && t - this._lastCollisionT > 2.0) {
      this._lastCollisionT = t;
      this._collision(t, 'IMU check (GUI)', `deceleration ${decel.toFixed(1)} m/s² while commanded ${cs.toFixed(2)} m/s`);
    }
  }
  _collision(t, source, detail) {
    this.s.collisions.push({ t, source, detail });
    this.emit('toast', { level: 'critical', text: `Possible collision: ${detail}` });
  }
  _on_collision(msg, t) { this._collision(t, 'robot', msg.data || 'collision reported'); }

  _on_joint_states(msg, t) {
    const W = this.s.wheels, map = this.cfg.robot.wheel_joints;
    const byName = {};
    (msg.name || []).forEach((n, i) => { byName[n] = i; });
    let any = false;
    for (const k of WHEEL_KEYS) {
      const i = byName[map[k]];
      if (i === undefined) continue;
      const v = msg.velocity && msg.velocity.length > i ? msg.velocity[i] : NaN;
      W.measured[k] = v; W.position[k] = msg.position ? msg.position[i] : NaN;
      this.s.hist.wheelMeas[k].push(t, v);
      any = true;
    }
    // Joints that are not one of the four configured wheels (e.g. the
    // simulation's 2-wheel TurtleBot) are still shown, as "extra" joints.
    W.extra = {};
    (msg.name || []).forEach((n, i) => {
      if (!Object.values(map).includes(n)) W.extra[n] = msg.velocity ? msg.velocity[i] : NaN;
    });
    W.hasMeasured = any; W.t = t;
  }

  _on_cmd_vel(msg, t) {
    const c = { vx: msg.linear.x, vy: msg.linear.y, wz: msg.angular.z, t };
    this.s.cmd = c;
    const w = bodyToWheels(c.vx, c.vy, c.wz, this.cfg.robot);
    WHEEL_KEYS.forEach((k, i) => { this.s.wheels.commanded[k] = w[i]; this.s.hist.wheelCmd[k].push(t, w[i]); });
  }

  _on_battery(msg, t) {
    const b = this.cfg.battery;
    let pct = msg.percentage;
    // Many drivers leave percentage as NaN; estimate it from the voltage
    // (linear between critical and full: rough, but honest about it).
    const estimated = !(pct >= 0 && pct <= 1);
    if (estimated) pct = Math.max(0, Math.min(1, (msg.voltage - b.critical_v) / (b.full_v - b.critical_v)));
    this.s.battery = { ...msg, pct, estimated, t, cells: (msg.cell_voltage || []).filter(Number.isFinite) };
    this.s.hist.battV.push(t, msg.voltage);
  }

  _on_camera(msg, t) {
    const fmt = (msg.format || 'jpeg').toLowerCase();
    const mime = fmt.includes('png') ? 'image/png' : 'image/jpeg';
    const url = typeof msg.data === 'string' && msg.data.startsWith('data:') ? msg.data : `data:${mime};base64,${msg.data}`;
    const prev = this.s.camera;
    const fps = prev ? 0.8 * (prev.fps || 0) + 0.2 * (1 / Math.max(1e-3, t - prev.t)) : 0;
    this.s.camera = { url, t, fps, frames: (prev ? prev.frames : 0) + 1, format: msg.format };
  }
  _on_classification(msg, t) {
    try { this.s.classification = { ...JSON.parse(msg.data), t }; }
    catch { this.s.classification = { object_class: msg.data, t }; }
  }

  // --------------------------------------------------------------- exploration + delivery
  _on_explore_status(msg, t) {
    const e = this.s.explore;
    if (msg.status !== e.status) e.history.push({ t, status: msg.status });
    e.status = msg.status; e.t = t;
    this._activity(t, `Exploration: ${msg.status.replace(/_/g, ' ')}`);
  }
  _on_explore_exits(msg) {
    this.s.exploreExits = (msg.frontiers || []).map((f) => ({ x: f.centroid.x, y: f.centroid.y }));
  }
  _on_frontiers(msg) {
    this.s.frontiers = (msg.frontiers || []).map((f) => ({
      x: f.centroid.x, y: f.centroid.y, size: (f.points || []).length, state: f.state ?? 0,
      points: (f.points || []).map((p) => [p.x, p.y]),
    }));
  }
  _on_delivery_objects(msg, t) {
    const objs = (msg.objects || []).map((o) => ({ ...o, x: o.pose.position.x, y: o.pose.position.y }));
    const M = this.s.mission;
    t = this.mclock();
    for (const o of objs) {
      const prev = this._prevObjState.get(o.id);
      if (prev !== undefined && prev !== o.state) {
        if (o.state === OBJ.DELIVERED) {
          M.deliveries.push({ id: o.id, exit_id: o.exit_id, t });
          this.emit('toast', { level: 'good', text: `${o.id} delivered to ${o.exit_id}` });
        } else if (o.state === OBJ.FAILED) {
          this.emit('toast', { level: 'critical', text: `${o.id} failed (gave up)` });
        }
      }
      this._prevObjState.set(o.id, o.state);
    }
    this.s.objects = objs;
  }
  _on_delivery_exits(msg) {
    this.s.exits = (msg.exits || []).map((e) => ({ ...e, x: e.pose.position.x, y: e.pose.position.y }));
  }
  _on_delivery_plan(msg, t) { this.s.plan = { ...msg, t }; }
  _on_plan_path(msg) { this.s.planPath = (msg.poses || []).map((p) => [p.pose.position.x, p.pose.position.y]); }
  _on_nav_path(msg) { this.s.navPath = (msg.poses || []).map((p) => [p.pose.position.x, p.pose.position.y]); }
  _on_mission_status(msg, t) {
    const M = this.s.mission;
    M.status = msg.data; M.statusT = t;
    this._activity(t, msg.data);
  }
  _activity(t, text) {
    const a = this.s.mission.activity;
    if (a.length && a[a.length - 1].text === text) return;
    a.push({ t, text });
    if (a.length > 200) a.shift();
  }
  _on_rosout(msg, t) {
    const lv = LOG_LEVEL[msg.level] || String(msg.level);
    this.s.logs.push({ t, stamp: stampSec(msg.stamp), level: lv, name: msg.name, msg: msg.msg });
    if (this.s.logs.length > 1000) this.s.logs.shift();
  }

  // --------------------------------------------------------------- derived state (call ~2x/s)
  tick() {
    const t = now();
    const s = this.s;
    const mt = this.mclock();
    // message rates over the last 5 s
    for (const st of Object.values(s.topics)) {
      const recent = st.rx.filter((x) => t - x < 5);
      st.hz = recent.length >= 2 ? (recent.length - 1) / Math.max(1e-3, recent[recent.length - 1] - recent[0]) : 0;
      if (t - st.lastRx > 5) st.hz = 0;
    }
    this._updatePhase(mt);
    s.faults = this._faults(t);
  }

  /** Mission phase from what the task manager and explore_lite report. */
  _updatePhase(t) {
    const s = this.s, M = s.mission;
    const ex = s.explore.status;
    let phase = 'idle';
    const objs = s.objects;
    if (objs.length) {
      const open = objs.some((o) => o.state === OBJ.WAITING || o.state === OBJ.CARRIED);
      phase = open ? 'delivering' : 'done';
    } else if (['returned_to_origin', 'exploration_complete', 'exploration_incomplete', 'return_failed'].includes(ex)) {
      phase = 'scanning';
    } else if (ex) {
      phase = 'exploring';
    } else if (s.pose && s.trail.length > 3) {
      phase = 'exploring';
    }
    if (phase !== 'idle' && !M.start) M.start = t;
    if (phase === 'done' && !M.end) M.end = t;
    if (phase !== 'done') M.end = 0;
    M.phase = phase;
  }

  /** Elapsed mission time (s). */
  elapsed() {
    const M = this.s.mission;
    if (!M.start) return 0;
    return (M.end || this.mclock()) - M.start;
  }

  /** First delivery (includes exploration) vs mean of later ones (proposal 2.7). */
  deliveryTiming() {
    const M = this.s.mission, d = M.deliveries;
    if (!d.length || !M.start) return null;
    const times = d.map((x, i) => x.t - (i === 0 ? M.start : d[i - 1].t));
    const first = times[0];
    const later = times.slice(1);
    const mean = later.length ? later.reduce((a, b) => a + b, 0) / later.length : NaN;
    return { times, first, laterMean: mean, faster: Number.isFinite(mean) ? 1 - mean / first : NaN };
  }

  objectCounts() {
    const c = { total: 0, waiting: 0, carried: 0, delivered: 0, failed: 0 };
    for (const o of this.s.objects) {
      c.total++;
      if (o.state === OBJ.WAITING) c.waiting++;
      else if (o.state === OBJ.CARRIED) c.carried++;
      else if (o.state === OBJ.DELIVERED) c.delivered++;
      else if (o.state === OBJ.FAILED) c.failed++;
    }
    return c;
  }

  /** Exits known: from the task manager if it published them, else explore_lite's. */
  knownExits() {
    if (this.s.exits.length) return this.s.exits.map((e) => ({ id: e.id, x: e.x, y: e.y }));
    return this.s.exploreExits.map((e, i) => ({ id: `exit ${i + 1}`, x: e.x, y: e.y, unnamed: true }));
  }

  /** Data age of a topic in seconds (Infinity if never received). */
  age(key) { const st = this.s.topics[key]; return st && st.lastRx ? now() - st.lastRx : Infinity; }

  /** 'good' | 'warning' (stale) | 'none' (never) for a topic. */
  health(key) {
    const a = this.age(key);
    if (!Number.isFinite(a)) return 'none';
    // map is periodic but slow (slam_toolbox ~ every few s): allow 30 s
    if (key === 'map' || key === 'costmap') return a > 30 ? 'warning' : 'good';
    if (EVENT_TOPICS.includes(key)) return 'good';
    return a > this.cfg.connection.stale_after_s ? 'warning' : 'good';
  }

  // --------------------------------------------------------------- faults
  _faults(t) {
    const s = this.s, cfg = this.cfg, F = [];
    const add = (level, title, detail, source) => F.push({ level, title, detail, source });

    if (s.control.estop) add('critical', 'Emergency stop is ON', 'No velocity command reaches the motors. Press E-STOP again to release.', 'GUI');
    if (s.conn.status === 'disconnected' || s.conn.status === 'error') {
      add('critical', 'No link to the robot', s.conn.detail || 'rosbridge is not reachable. The robot stops by itself within 10 s (NFR-8) if safety_mux runs.', 'link');
    }
    if (s.conn.status === 'connected') {
      const lat = Math.max(...['scan', 'odom', 'imu'].map((k) => (s.topics[k] && Number.isFinite(s.topics[k].latencyMs) ? s.topics[k].latencyMs : 0)));
      if (lat > cfg.connection.latency_target_ms) add('serious', `Telemetry latency ${lat.toFixed(0)} ms`, `Above the ${cfg.connection.latency_target_ms} ms target (NFR-7). Check Wi-Fi signal and load.`, 'link');
      for (const k of ESSENTIAL_TOPICS) {
        const h = this.health(k);
        if (h === 'warning') add('serious', `${FRIENDLY[k]} stopped`, `Nothing on ${cfg.topics[k].name} for ${this.age(k).toFixed(0)} s.`, cfg.topics[k].name);
      }
    }
    const b = s.battery;
    if (b && t - b.t < 30) {
      if (b.voltage <= cfg.battery.critical_v) add('critical', `Battery critical: ${b.voltage.toFixed(2)} V`, `Below ${cfg.battery.critical_v} V (${(cfg.battery.critical_v / cfg.battery.cells).toFixed(1)} V/cell). Stop and charge now to protect the LiPo.`, 'battery');
      else if (b.voltage <= cfg.battery.warn_v) add('warning', `Battery low: ${b.voltage.toFixed(2)} V`, 'Finish the run and charge soon.', 'battery');
    }
    const nCol = s.collisions.length;
    if (nCol > cfg.mission.max_collisions) add('critical', `${nCol} collisions this run`, `More than the ${cfg.mission.max_collisions} allowed (NFR-6). The robot should stop and ask for help.`, 'collision');
    else if (nCol) add('warning', `${nCol} collision this run`, s.collisions[nCol - 1].detail, 'collision');

    const ex = s.explore.status;
    if (ex === 'return_failed') add('serious', 'Robot could not return to the start', 'explore_lite gave up returning to its initial pose.', 'explore_lite');
    if (ex === 'exploration_incomplete') add('warning', 'Exploration incomplete', 'Some frontiers could not be reached and were abandoned.', 'explore_lite');
    const exitsKnown = this.knownExits().length;
    if (['returned_to_origin', 'exploration_complete', 'exploration_incomplete', 'return_failed'].includes(ex) &&
        exitsKnown < cfg.mission.expected_exits) {
      add('critical', `Only ${exitsKnown} of ${cfg.mission.expected_exits} exits found`, 'Exploration finished without every exit. Human assistance needed (proposal 2.3.1).', 'explore_lite');
    }
    const p = s.plan;
    if (p && p.status === 1) add('warning', 'Plan leaves objects out', (p.unplanned_object_ids || []).map((id, i) => `${id}: ${(p.unplanned_reasons || [])[i] || ''}`).join('; '), 'global_planner');
    if (p && p.status === 3) add('serious', 'Planner has no plan', p.message || '', 'global_planner');
    const failed = s.objects.filter((o) => o.state === OBJ.FAILED);
    if (failed.length) add('serious', `${failed.length} object(s) failed`, failed.map((o) => o.id).join(', '), 'task_manager');
    const el = this.elapsed();
    if (el > cfg.mission.time_limit_s && s.mission.phase !== 'done') add('serious', 'Over the 30-minute limit', 'NFR-4: the full task should finish within 30 minutes.', 'mission');
    const errs = s.logs.filter((l) => (l.level === 'ERROR' || l.level === 'FATAL') && t - l.t < 60);
    if (errs.length) add('serious', `${errs.length} error(s) in the ROS log (last minute)`, `${errs[errs.length - 1].name}: ${errs[errs.length - 1].msg}`, '/rosout');
    return F;
  }
}

/** Make a message small enough to show in Developer mode (long arrays shortened). */
function summarise(msg, depth = 0) {
  if (msg === null || typeof msg !== 'object') {
    if (typeof msg === 'string' && msg.length > 200) return `<${msg.length} chars>`;
    return msg;
  }
  if (Array.isArray(msg) || ArrayBuffer.isView(msg)) {
    if (msg.length > 12) {
      const head = Array.from(msg.slice(0, 6)).map((x) => summarise(x, depth + 1));
      return [...head, `… ${msg.length} items`];
    }
    return Array.from(msg).map((x) => summarise(x, depth + 1));
  }
  if (depth > 6) return '{…}';
  const out = {};
  for (const k of Object.keys(msg)) out[k] = summarise(msg[k], depth + 1);
  return out;
}
