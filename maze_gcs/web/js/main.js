// =============================================================================
// main.js – starts the GUI
//
//   loadConfig()  -> settings (config/gcs.yaml through /config.json, or defaults)
//   Store         -> the data model every view reads
//   RosLink       -> real robot through rosbridge      } one of them feeds the
//   DemoSim       -> simulated robot (no ROS needed)    } store at a time
//   views/*       -> one object per tab: mount() once, render() 10x per second
//
// Only the visible tab is redrawn, so hidden tabs cost nothing.
// URL options: ?source=demo|live  ?mode=dev  ?tab=wheels  ?url=ws://host:9090  ?maze=3|5
// =============================================================================

import { loadConfig } from './config.js';
import { Store } from './store.js';
import { RosLink } from './ros_link.js';
import { DemoSim } from './demo_sim.js';
import { Controls, isTyping } from './views/controls.js';
import { OverviewView, PHASE_LABEL } from './views/overview.js';
import { MapPage } from './views/map_page.js';
import { ObjectsView } from './views/objects.js';
import { WheelsView } from './views/wheels.js';
import { LidarView } from './views/lidar.js';
import { ImuView } from './views/imu.js';
import { CameraView } from './views/camera.js';
import { SystemView } from './views/system.js';
import { TopicsView } from './views/topics.js';
import { mmss, setHTML } from './views/ui.js';

const $ = (sel) => document.querySelector(sel);
const params = new URLSearchParams(location.search);
const saved = (k, d) => { try { return localStorage.getItem('gcs.' + k) ?? d; } catch { return d; } };
const save = (k, v) => { try { localStorage.setItem('gcs.' + k, v); } catch { /* storage unavailable */ } };

class App {
  async init() {
    this.cfg = await loadConfig();
    this.store = new Store(this.cfg);
    this.ros = new RosLink(this.cfg, this.store);
    this.sim = new DemoSim(this.cfg, this.store);
    this.sim.sizeM = [3, 5].includes(+params.get('maze')) ? +params.get('maze') : (+saved('maze', 3) === 5 ? 5 : 3);
    this.controls = new Controls(this);
    this.store.on('toast', (t) => this.toast(t.level, t.text));

    this.views = {
      overview: new OverviewView(this), map: new MapPage(this), objects: new ObjectsView(this),
      wheels: new WheelsView(this), lidar: new LidarView(this), imu: new ImuView(this),
      camera: new CameraView(this), system: new SystemView(this), topics: new TopicsView(this),
    };
    for (const [k, v] of Object.entries(this.views)) v.mount($(`#page-${k}`));

    this._wireHeader();
    this.setTheme(params.get('theme') || saved('theme', 'dark'));
    this.setMode(params.get('mode') || saved('mode', 'simple'));
    this.showTab(params.get('tab') || saved('tab', 'overview'));
    // Served by gcs_web_server -> it is a real robot setup: go live by default.
    const src = params.get('source') || (this.cfg.served_by_ros ? 'live' : 'demo');
    this.setSource(src);

    setInterval(() => this.store.tick(), 500);
    this.store.tick();
    const loop = () => { this.render(); setTimeout(() => requestAnimationFrame(loop), 90); };
    loop();
  }

  /** The command target: RosLink when live, DemoSim in demo. */
  backend() { return this.source === 'live' ? this.ros : this.sim; }
  dev() { return this.mode === 'dev'; }

  // ------------------------------------------------------------------ header controls
  _wireHeader() {
    $('#sourceSeg').addEventListener('click', (e) => { const s = e.target.dataset.source; if (s && s !== this.source) this.setSource(s); });
    $('#modeSeg').addEventListener('click', (e) => { if (e.target.dataset.mode) this.setMode(e.target.dataset.mode); });
    $('#themeBtn').addEventListener('click', () => this.setTheme(document.documentElement.dataset.theme === 'dark' ? 'light' : 'dark'));
    $('#estopBtn').addEventListener('click', () => this.toggleEstop());
    $('#tabs').addEventListener('click', (e) => { const b = e.target.closest('[data-tab]'); if (b) this.showTab(b.dataset.tab); });
    $('#connectBtn').addEventListener('click', () => { save('url', $('#rosUrl').value); this.ros.connect($('#rosUrl').value.trim()); });
    $('#simSpeedSeg').addEventListener('click', (e) => { if (e.target.dataset.speed) { this.sim.speed = +e.target.dataset.speed; this._markSpeed(); } });
    $('#newMazeBtn').addEventListener('click', () => { this.sim.boot(); this.toast('good', `New random ${this.sim.sizeM} m × ${this.sim.sizeM} m maze`); });
    // Maze size (demo only): 3 m = 6 x 6 cells, 5 m = 10 x 10 cells. Changing it starts a new maze.
    $('#mazeSizeSeg').addEventListener('click', (e) => {
      const m = +e.target.dataset.size;
      if (!m || m === this.sim.sizeM) return;
      this.sim.sizeM = m; save('maze', m); this._markMazeSize();
      if (this.source === 'demo') { this.sim.boot(); this.toast('good', `New random ${m} m × ${m} m maze`); }
    });
    $('#bumpBtn').addEventListener('click', () => this.sim.bump());
    window.addEventListener('keydown', (e) => {
      if (isTyping(e.target)) return;
      if (e.code === 'Space') { e.preventDefault(); this.toggleEstop(); }
      const n = parseInt(e.key, 10);
      if (n >= 1 && n <= 9) { const tabs = [...document.querySelectorAll('#tabs [data-tab]')].filter((b) => b.offsetParent); if (tabs[n - 1]) this.showTab(tabs[n - 1].dataset.tab); }
    });
  }
  _markMazeSize() { document.querySelectorAll('#mazeSizeSeg button').forEach((b) => b.classList.toggle('on', +b.dataset.size === this.sim.sizeM)); }
  _markSpeed() { document.querySelectorAll('#simSpeedSeg button').forEach((b) => b.classList.toggle('on', +b.dataset.speed === this.sim.speed)); }

  setSource(src) {
    this.source = src;
    document.querySelectorAll('#sourceSeg button').forEach((b) => b.classList.toggle('on', b.dataset.source === src));
    $('#demoBanner').hidden = src !== 'demo';
    $('#liveBanner').hidden = src !== 'live';
    if (src === 'demo') {
      this.ros.disconnect();
      this.sim.boot();
      this._markSpeed();
      this._markMazeSize();
    } else {
      this.sim.halt();
      this.store.reset();
      this.store.mclock = () => Date.now() / 1000;
      const url = params.get('url') || saved('url', '') || this.ros.defaultUrl();
      $('#rosUrl').value = url;
      this.ros.connect(url);
    }
  }
  setMode(m) {
    this.mode = m === 'dev' ? 'dev' : 'simple';
    document.body.classList.toggle('mode-dev', this.mode === 'dev');
    document.body.classList.toggle('mode-simple', this.mode !== 'dev');
    document.querySelectorAll('#modeSeg button').forEach((b) => b.classList.toggle('on', b.dataset.mode === this.mode));
    if (this.mode !== 'dev' && this.tab === 'topics') this.showTab('overview');
    save('mode', this.mode);
  }
  setTheme(t) { document.documentElement.dataset.theme = t; save('theme', t); }
  showTab(t) {
    if (!this.views[t] || (t === 'topics' && this.mode !== 'dev')) t = 'overview';
    this.tab = t;
    document.querySelectorAll('#tabs [data-tab]').forEach((b) => b.classList.toggle('on', b.dataset.tab === t));
    document.querySelectorAll('.page').forEach((p) => p.classList.toggle('on', p.id === `page-${t}`));
    save('tab', t);
  }
  toggleEstop() {
    const on = !this.store.s.control.estop;
    this.backend().setEstop(on);
    this.toast(on ? 'critical' : 'good', on ? 'E-STOP engaged: all motion blocked' : 'E-STOP released');
  }

  toast(level, text) {
    const el = document.createElement('div'); el.className = `toast ${level}`; el.textContent = text;
    $('#toasts').appendChild(el);
    setTimeout(() => el.remove(), 4500);
    while ($('#toasts').children.length > 4) $('#toasts').firstChild.remove();
  }

  // ------------------------------------------------------------------ render
  render() {
    const s = this.store.s, cfg = this.cfg;
    // connection pill
    const c = s.conn;
    const lvl = c.source === 'demo' ? 'good' : { connected: 'good', connecting: 'warning', error: 'critical', disconnected: 'critical' }[c.status] || '';
    $('#connPill .dot').className = `dot ${lvl} ${c.status === 'connecting' ? 'pulse' : ''}`;
    $('#connText').textContent = c.source === 'demo' ? 'Simulated robot' : { connected: 'Connected', connecting: 'Connecting…', error: 'No connection', disconnected: 'Disconnected', idle: '—' }[c.status];
    const lat = ['scan', 'odom', 'imu'].map((k) => s.topics[k]?.latencyMs).filter(Number.isFinite);
    $('#latencyPill').textContent = lat.length ? `latency ${Math.max(...lat).toFixed(0)} ms` : 'latency –';
    $('#estopBtn').classList.toggle('active', s.control.estop);
    $('#estopText').textContent = s.control.estop ? 'E-STOP ON · release' : 'E-STOP';
    if (c.source === 'live') $('#liveHint').innerHTML = c.detail ? c.detail : c.status === 'connected' ? `Connected. ${this.ros.nodes.length} ROS nodes visible.` : 'Start it with <code>ros2 launch maze_gcs gcs.launch.py</code>';

    // always-visible strip
    const n = this.store.objectCounts(), el = this.store.elapsed(), b = s.battery;
    const crit = s.faults.filter((f) => f.level === 'critical').length;
    const bl = b ? (b.voltage <= cfg.battery.critical_v ? 'critical' : b.voltage <= cfg.battery.warn_v ? 'warning' : 'good') : 'none';
    setHTML($('#strip'), `
      <div><div class="k">Mission</div><div class="v">${s.control.estop ? '<span class="status critical">E-STOP</span>' : PHASE_LABEL[s.mission.phase]}</div></div>
      <div><div class="k">Objects delivered</div><div class="v">${n.delivered} <small>of ${n.total || '–'}</small></div></div>
      <div><div class="k">Mission time</div><div class="v num">${mmss(el)} <small>/ ${mmss(cfg.mission.time_limit_s)}</small></div></div>
      <div><div class="k">Exits found</div><div class="v">${this.store.knownExits().length} <small>of ${cfg.mission.expected_exits}</small></div></div>
      <div><div class="k">Battery</div><div class="v">${b ? `<span class="status ${bl}">${b.voltage.toFixed(1)} V · ${(b.pct * 100).toFixed(0)}%</span>` : '<span class="status none">no data</span>'}</div></div>
      <div><div class="k">Faults</div><div class="v">${s.faults.length ? `<span class="status ${crit ? 'critical' : 'warning'}">${s.faults.length} active</span>` : '<span class="status good">none</span>'}</div></div>`);

    // fault badge on the Overview tab
    const tabBtn = document.querySelector('#tabs [data-tab=overview]');
    let badgeEl = tabBtn.querySelector('.badge');
    if (s.faults.length) { if (!badgeEl) { badgeEl = document.createElement('span'); badgeEl.className = 'badge'; tabBtn.appendChild(badgeEl); } badgeEl.textContent = s.faults.length; }
    else if (badgeEl) badgeEl.remove();

    try { this.views[this.tab].render(); } catch (e) { console.error('render', this.tab, e); }
  }
}

window.gcs = new App();
window.gcs.init();
