// =============================================================================
// views/overview.js – everything important on one screen
// Mission progress, compact map, controls (FR-11), faults, sensor health.
// =============================================================================

import { MapView } from './map_view.js';
import { badge, esc, mmss, setHTML, head, meter, ago, topicBadge } from './ui.js';
import { describeMotion } from '../kinematics.js';
import { FRIENDLY } from '../config.js';

export const PHASES = [
  { key: 'exploring', title: 'Explore & map', sub: 'find every corridor and exit' },
  { key: 'scanning', title: 'Scan objects', sub: 'classify them at the entrance' },
  { key: 'delivering', title: 'Deliver', sub: 'one object per trip' },
  { key: 'done', title: 'Done', sub: 'all objects at their exits' },
];
export const PHASE_LABEL = { idle: 'Waiting to start', exploring: 'Exploring', scanning: 'Scanning objects', delivering: 'Delivering', done: 'Complete' };

/** Render a list of faults (shared with the Power & system tab). */
export function faultsHTML(faults, dev) {
  if (!faults.length) return '<div class="all-clear">✓ No faults. Everything reported is within limits.</div>';
  const icon = { critical: '!', serious: '▲', warning: '•' };
  return `<div class="faults">${faults.map((f) => `
    <div class="fault ${f.level}"><span class="ic">${icon[f.level] || '•'}</span>
      <div><div class="t">${esc(f.title)}</div><div class="d">${esc(f.detail)}</div></div>
      <span class="when">${f.level}${dev ? `<br>${esc(f.source)}` : ''}</span></div>`).join('')}</div>`;
}

export class OverviewView {
  constructor(app) { this.app = app; }

  mount(el) {
    el.innerHTML = `${head('Overview', 'The mission at a glance. Switch to <b>Developer</b> view for topic names and raw values.')}
      <div class="grid g-main">
        <div class="grid">
          <div class="card"><h2>Mission</h2>
            <div class="stepper" id="ovStep"></div>
            <div class="doing" id="ovDoing"></div>
            <div class="stats" id="ovStats"></div>
          </div>
          <div class="card"><h2>Maze map <span class="src">open the Maze map tab for layers and details</span></h2>
            <div id="ovMap"></div>
            <div class="legend" style="margin-top:8px">
              <span><i class="swatch" style="background:var(--accent)"></i>Robot</span>
              <span><i class="swatch" style="background:var(--map-wall)"></i>Wall</span>
              <span><i class="swatch" style="background:var(--map-free)"></i>Explored floor</span>
              <span><i class="swatch" style="background:var(--map-unknown)"></i>Not yet seen</span>
              <span><i class="swatch" style="background:var(--s7)"></i>Frontier</span>
              <span><i class="swatch" style="background:var(--s4)"></i>Planned route</span>
              <span>■ Exit · ● Object (colour = its exit)</span>
            </div>
          </div>
        </div>
        <div class="grid" style="align-content:start">
          <div class="card"><h2>Controls</h2><div id="ovCtl"></div></div>
          <div class="card"><h2>Faults &amp; warnings</h2><div id="ovFaults"></div></div>
          <div class="card"><h2>Robot health</h2><div id="ovHealth"></div></div>
        </div>
      </div>`;
    this.map = new MapView(el.querySelector('#ovMap'), this.app.store, { compact: true });
    this.app.controls.mount(el.querySelector('#ovCtl'));
    this.el = el;
  }

  render() {
    const { store, cfg } = this.app, s = store.s, M = s.mission, dev = this.app.dev();
    this.map.draw();
    this.app.controls.render();

    // phase stepper
    const idx = PHASES.findIndex((p) => p.key === M.phase);
    setHTML(this.el.querySelector('#ovStep'), PHASES.map((p, i) =>
      `<div class="step ${i < idx || M.phase === 'done' ? 'done' : i === idx ? 'now' : ''}"><b>${i + 1}. ${p.title}</b>${p.sub}</div>`).join(''));

    // what the robot is doing, in words
    const c = s.cmd, od = s.odom;
    let doing = M.status || PHASE_LABEL[M.phase];
    if (M.phase === 'idle' && !M.status) doing = 'Waiting for the start command.';
    if (s.control.estop) doing = 'EMERGENCY STOP: the robot is not allowed to move.';
    else if (s.control.override) doing = 'Manual drive: the operator is driving.';
    else if (s.control.hold) doing = 'Holding position (controlled stop). Press Resume to continue.';
    const motion = od ? describeMotion(od.vx, od.vy, od.wz) : (s.topics.cmd_vel ? describeMotion(c.vx, c.vy, c.wz) : '');
    setHTML(this.el.querySelector('#ovDoing'), `${esc(doing)}<br><span class="muted">${esc(motion)}${dev && M.statusT ? ` · task manager update ${ago(M.statusT)}` : ''}</span>`);

    // key numbers
    const n = store.objectCounts(), el = store.elapsed(), lim = cfg.mission.time_limit_s;
    const exits = store.knownExits().length, ex = cfg.mission.expected_exits;
    const col = s.collisions.length, maxC = cfg.mission.max_collisions;
    const tm = store.deliveryTiming();
    const tiles = [
      `<div class="stat hero"><div class="k">Objects delivered</div><div class="v">${n.delivered}<small>/ ${n.total || '–'}</small></div>
        ${meter(n.total ? n.delivered / n.total : 0, 'good')}<div class="sub">${n.carried ? `${n.carried} being carried · ` : ''}${n.waiting} waiting${n.failed ? ` · ${n.failed} failed` : ''}</div></div>`,
      `<div class="stat hero"><div class="k">Mission time</div><div class="v num">${mmss(el)}<small>/ ${mmss(lim)}</small></div>
        ${meter(el / lim, el > lim ? 'critical' : el > lim * 0.8 ? 'warning' : '')}<div class="sub">NFR-4: finish within ${lim / 60} min</div></div>`,
      `<div class="stat"><div class="k">Exits found</div><div class="v">${exits}<small>/ ${ex}</small></div><div class="sub">${exits >= ex ? badge('good', 'all found') : badge('none', 'searching')}</div></div>`,
      `<div class="stat"><div class="k">Collisions</div><div class="v">${col}<small>max ${maxC}</small></div><div class="sub">${col > maxC ? badge('critical', 'over limit') : col ? badge('warning', 'at limit') : badge('good', 'none')}</div></div>`,
    ];
    if (tm && Number.isFinite(tm.laterMean)) tiles.push(`<div class="stat"><div class="k">Later trips vs first</div><div class="v">${(tm.faster * 100).toFixed(0)}%<small>faster</small></div><div class="sub">${tm.faster >= 0.3 ? badge('good', 'meets ≥ 30% target') : badge('warning', 'target ≥ 30%')}</div></div>`);
    setHTML(this.el.querySelector('#ovStats'), tiles.join(''));

    setHTML(this.el.querySelector('#ovFaults'), faultsHTML(s.faults, dev));

    // sensor health
    const b = s.battery;
    const rows = [
      ['LiDAR', 'scan', s.scan ? `${s.scan.valid} points · nearest wall ${s.scan.minR.toFixed(2)} m` : ''],
      ['IMU', 'imu', s.imu && Number.isFinite(s.imu.yaw) ? `heading ${(s.imu.yaw * 180 / Math.PI).toFixed(0)}°` : ''],
      ['Wheel encoders', 'joint_states', s.wheels.hasMeasured ? 'all four wheels reporting' : Object.keys(s.wheels.extra).length ? `${Object.keys(s.wheels.extra).length} other joints` : ''],
      ['Robot position', 'tf', s.pose ? `(${s.pose.x.toFixed(2)}, ${s.pose.y.toFixed(2)}) m` : ''],
      ['Maze map', 'map', s.map ? `${(s.map.counts.free * s.map.res * s.map.res).toFixed(1)} m² explored` : ''],
      ['Camera', 'camera', s.camera ? `${s.camera.fps.toFixed(1)} fps` : ''],
      ['Battery', 'battery', b ? `${b.voltage.toFixed(2)} V · ${(b.pct * 100).toFixed(0)}%` : ''],
    ];
    setHTML(this.el.querySelector('#ovHealth'), `<table>${rows.map(([name, key, txt]) =>
      `<tr><td>${name}${dev ? `<div class="small muted mono">${esc(cfg.topics[key].name)}</div>` : ''}</td><td>${topicBadge(store, key)}</td><td class="small muted">${esc(txt)}</td></tr>`).join('')}</table>`);
  }
}

export { FRIENDLY };
