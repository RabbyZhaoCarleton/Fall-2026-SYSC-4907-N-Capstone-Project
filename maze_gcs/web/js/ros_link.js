// =============================================================================
// ros_link.js – the live connection to ROS 2 (through rosbridge_server)
//
// rosbridge_server runs a WebSocket (default port 9090) that turns ROS 2
// topics and services into JSON. roslib.js (vendor/roslib.min.js) is the
// browser side of that protocol. This file:
//
//  * subscribes to every topic in config.topics and hands each message to
//    Store.ingest(key, msg);
//  * publishes the GUI's commands (FR-11): manual drive, e-stop, hold,
//    heartbeat, explore pause/resume; and calls the start/stop services;
//  * measures the clock offset between this computer and ROS (rosapi's
//    get_time service) so message latency can be checked against NFR-7.
//
// RosLink and DemoSim offer the same command methods (start, stop, resume,
// setEstop, setOverride, teleop), so the controls do not care which one runs.
// =============================================================================

import { now } from './store.js';

/* global ROSLIB */

export class RosLink {
  constructor(cfg, store) {
    this.cfg = cfg;
    this.store = store;
    this.ros = null;
    this.subs = [];
    this.pubs = {};
    this.timers = [];
    this.nodes = [];
    this.topicList = [];
  }

  /** Default rosbridge URL: same host that served the page, port from config. */
  defaultUrl() {
    if (this.cfg.connection.rosbridge_url) return this.cfg.connection.rosbridge_url;
    const host = location.hostname || 'localhost';
    return `ws://${host}:${this.cfg.connection.rosbridge_port || 9090}`;
  }

  connect(url) {
    this.disconnect();
    const conn = this.store.s.conn;
    conn.source = 'live'; conn.url = url; conn.status = 'connecting'; conn.detail = '';
    if (typeof ROSLIB === 'undefined') {
      conn.status = 'error'; conn.detail = 'roslib.js did not load (vendor/roslib.min.js missing).';
      return;
    }
    const ros = this.ros = new ROSLIB.Ros({ url });
    ros.on('connection', () => {
      conn.status = 'connected'; conn.connectedAt = now(); conn.detail = '';
      this.store.emit('toast', { level: 'good', text: `Connected to ${url}` });
      this._subscribeAll();
      this._advertiseAll();
      // rosapi starts a moment after rosbridge: wait before the first query
      // (otherwise rosbridge logs "Service /rosapi/... does not exist").
      setTimeout(() => { this.syncClock(); this.refreshGraph(); }, 2000);
      this.timers.push(setInterval(() => this.syncClock(), 5000));
      this.timers.push(setInterval(() => this.refreshGraph(), 5000));
      // Heartbeat (NFR-8): twist_mux stops the robot if this stops arriving.
      this.timers.push(setInterval(() => this._pub('heartbeat', { data: false }), 500));
      // Re-send latched-style states so a late twist_mux still sees them.
      this.timers.push(setInterval(() => {
        const c = this.store.s.control;
        this._pub('estop', { data: c.estop });
        this._pub('hold', { data: c.hold });
      }, 1000));
    });
    ros.on('error', () => {
      conn.status = 'error';
      conn.detail = `Cannot reach rosbridge at ${url}. Is "ros2 launch maze_gcs gcs.launch.py" running?`;
    });
    ros.on('close', () => {
      if (conn.status === 'connected') this.store.emit('toast', { level: 'critical', text: 'Link to the robot lost' });
      if (conn.status !== 'error') { conn.status = 'disconnected'; conn.detail = 'rosbridge connection closed.'; }
      this._clearTimers();
    });
  }

  disconnect() {
    this._clearTimers();
    this.subs.forEach((s) => { try { s.unsubscribe(); } catch (_) { /* ignore */ } });
    this.subs = []; this.pubs = {};
    if (this.ros) { try { this.ros.close(); } catch (_) { /* ignore */ } }
    this.ros = null;
  }
  _clearTimers() { this.timers.forEach(clearInterval); this.timers = []; }

  // ----------------------------------------------------------------- topics in
  _subscribeAll() {
    for (const [key, t] of Object.entries(this.cfg.topics)) {
      const opts = {
        ros: this.ros, name: t.name, messageType: t.type,
        throttle_rate: t.throttle_ms || 0, queue_length: 1,
      };
      // Latched topics (/delivery/*, /explore/exits, /tf_static, /map): rosbridge
      // looks at the publishers' QoS and subscribes transient-local when they
      // do, so a GUI opened late still gets the last message.
      if (key === 'tf') opts.queue_length = 50;   // keep every transform: map->odom arrives rarely
      if (key === 'rosout') opts.queue_length = 100;
      const sub = new ROSLIB.Topic(opts);
      sub.subscribe((msg) => this.store.ingest(key, msg));
      this.subs.push(sub);
    }
  }

  // ----------------------------------------------------------------- commands out
  _advertiseAll() {
    for (const k of ['teleop_cmd_vel', 'estop', 'hold', 'heartbeat', 'explore_resume']) {
      const c = this.cfg.commands[k];
      this.pubs[k] = new ROSLIB.Topic({ ros: this.ros, name: c.name, messageType: c.type, queue_size: 1 });
    }
  }
  _pub(key, msg) { if (this.pubs[key]) this.pubs[key].publish(msg); }

  /**
   * Call a std_srvs/Trigger service from config.commands. If no node offers
   * it (e.g. the real task_manager is not written yet), skip the call instead
   * of letting rosbridge log an InvalidServiceException, and say so.
   */
  _callTrigger(key) {
    const c = this.cfg.commands[key];
    return new Promise((resolve) => {
      if (!this.ros) return resolve({ ok: false, text: 'not connected' });
      this.ros.getServices((list) => {
        if (!list.includes(c.name)) {
          resolve({ ok: false, missing: true, text: `${c.name} is not offered by any node, so it was not called` });
          return;
        }
        this._doCall(c, resolve);
      }, () => this._doCall(c, resolve));
    });
  }
  _doCall(c, resolve) {
    const srv = new ROSLIB.Service({ ros: this.ros, name: c.name, serviceType: c.type });
    const timer = setTimeout(() => resolve({ ok: false, text: `${c.name}: no answer (is the node running?)` }), 4000);
    srv.callService({}, (res) => { clearTimeout(timer); resolve({ ok: !!res.success, text: `${c.name}: ${res.message || (res.success ? 'ok' : 'refused')}` }); },
      (err) => { clearTimeout(timer); resolve({ ok: false, text: `${c.name}: ${err}` }); });
  }

  /** Start the mission: resume exploration and call the task manager's start service. */
  async start() {
    this.store.s.control.hold = false;
    this._pub('hold', { data: false });
    this._pub('explore_resume', { data: true });
    return this._callTrigger('start_service');
  }
  /** Controlled stop: hold Nav2 (twist_mux lock), pause exploration, tell the task manager. */
  async stop() {
    this.store.s.control.hold = true;
    this._pub('hold', { data: true });
    this._pub('explore_resume', { data: false });
    this._pub('teleop_cmd_vel', zeroTwist());
    const res = await this._callTrigger('stop_service');
    // The hold lock and the exploration pause above already stop the robot;
    // the service only tells the task manager. A missing service is not a failure.
    if (res.missing) return { ok: true, text: `Holding position (Nav2 blocked, exploration paused). Note: ${res.text}.` };
    return res;
  }
  async resume() {
    this.store.s.control.hold = false;
    this._pub('hold', { data: false });
    this._pub('explore_resume', { data: true });
    return { ok: true, text: 'Resumed' };
  }
  setEstop(on) {
    this.store.s.control.estop = on;
    this._pub('estop', { data: on });
    if (on) this._pub('teleop_cmd_vel', zeroTwist());
  }
  setOverride(on) {
    this.store.s.control.override = on;
    if (!on) for (let i = 0; i < 3; i++) this._pub('teleop_cmd_vel', zeroTwist());
  }
  /** Manual drive command (called ~10x/s by the joystick while override is on). */
  teleop(vx, vy, wz) {
    const c = this.store.s.control;
    c.teleop = { vx, vy, wz };
    if (!c.override || c.estop) return;
    this._pub('teleop_cmd_vel', { linear: { x: vx, y: vy, z: 0 }, angular: { x: 0, y: 0, z: wz } });
  }

  // ----------------------------------------------------------------- ROS graph + clock
  /**
   * Clock offset: ask rosapi for ROS time, assume the answer was produced half
   * way through the round trip. offset = ros_time - local_time, so
   * latency = local_receive + offset - header.stamp.
   */
  syncClock() {
    if (!this.ros) return;
    const srv = new ROSLIB.Service({ ros: this.ros, name: '/rosapi/get_time', serviceType: 'rosapi_msgs/srv/GetTime' });
    const t0 = now();
    srv.callService({}, (res) => {
      const t1 = now();
      const ros = res.time.sec + res.time.nanosec * 1e-9;
      const c = this.store.s.conn;
      c.rttMs = (t1 - t0) * 1000;
      c.clockOffset = ros - (t0 + t1) / 2;
    }, () => {});
  }
  refreshGraph() {
    if (!this.ros) return;
    this.ros.getNodes((n) => { this.nodes = n.slice().sort(); }, () => {});
    this.ros.getTopics((r) => { this.topicList = r.topics.map((t, i) => ({ name: t, type: r.types[i] })); }, () => {});
  }
}

function zeroTwist() { return { linear: { x: 0, y: 0, z: 0 }, angular: { x: 0, y: 0, z: 0 } }; }
