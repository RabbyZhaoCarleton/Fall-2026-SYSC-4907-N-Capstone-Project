// =============================================================================
// views/system.js – Power & system tab
// Battery (3S LiPo), link to the robot (NFR-7 latency, NFR-8 link loss),
// exploration status, faults, and the task manager's activity log.
// =============================================================================

import { TimeChart } from '../widgets/charts.js';
import { faultsHTML } from './overview.js';
import { esc, setHTML, head, src, badge, meter, mmss, clock, ago } from './ui.js';
import { histProxy } from './ui.js';
import { now } from '../store.js';

export class SystemView {
  constructor(app) { this.app = app; }

  mount(el) {
    const { cfg, store } = this.app, H = histProxy(store), B = cfg.battery;
    el.innerHTML = `${head('Power &amp; system', 'Battery, the link to the robot, and everything the system has reported.')}
      <div class="grid g3">
        <div class="card"><h2>Battery ${src(cfg, 'battery')}</h2><div id="syBat"></div></div>
        <div class="card span2"><h2>Battery voltage</h2>
          <p class="explain simple-only">A 3S LiPo is full at ${B.full_v} V and must not go below ${B.critical_v} V (dashed line), or it can be damaged.</p>
          <div class="chart" id="syBatChart"></div></div>
        <div class="card"><h2>Link to the robot</h2><div id="syLink"></div></div>
        <div class="card span2"><h2>Telemetry latency (LiDAR, odometry, IMU)</h2><div class="chart" id="syLat"></div></div>
        <div class="card span2"><h2>Faults &amp; warnings</h2><div id="syFaults"></div></div>
        <div class="card"><h2>Exploration ${src(cfg, 'explore_status')}</h2><div id="syExp"></div></div>
        <div class="card span-all"><h2>Activity (task manager and exploration) ${src(cfg, 'mission_status', 'explore_status')}</h2><div id="syAct"></div></div>
      </div>`;
    this.el = el;
    this.charts = [
      new TimeChart(el.querySelector('#syBatChart'), { window: 600, unit: 'V', zero: false, min: B.critical_v - 0.4, max: B.full_v + 0.1,
        series: [{ label: 'Voltage', color: '--s1', data: () => H.battV }], threshold: { value: B.critical_v, label: `critical ${B.critical_v} V` } }),
      new TimeChart(el.querySelector('#syLat'), { unit: 'ms', min: 0, digits: 0, series: [{ label: 'Latency', color: '--s3', data: () => H.latency }],
        threshold: { value: cfg.connection.latency_target_ms, label: `NFR-7 limit ${cfg.connection.latency_target_ms} ms` } }),
    ];
  }

  render() {
    const { store, cfg } = this.app, s = store.s, b = s.battery, B = cfg.battery, dev = this.app.dev();
    this.charts.forEach((c) => c.draw());

    if (b) {
      const lvl = b.voltage <= B.critical_v ? 'critical' : b.voltage <= B.warn_v ? 'warning' : 'good';
      // time left: straight line through the last 2 minutes of voltage readings
      const H = s.hist.battV, t0 = now() - 120; const pts = [];
      for (let i = 0; i < H.t.length; i++) if (H.t[i] > t0) pts.push([H.t[i], H.v[i]]);
      let left = NaN;
      if (pts.length > 10) {
        const n = pts.length, mt = pts.reduce((a, p) => a + p[0], 0) / n, mv = pts.reduce((a, p) => a + p[1], 0) / n;
        const slope = pts.reduce((a, p) => a + (p[0] - mt) * (p[1] - mv), 0) / pts.reduce((a, p) => a + (p[0] - mt) ** 2, 0);
        if (slope < -1e-5) left = (b.voltage - B.critical_v) / -slope;
      }
      const up = H.t.length ? now() - H.t[0] : 0;
      setHTML(this.el.querySelector('#syBat'), `
        <div class="stats"><div class="stat hero"><div class="k">Voltage</div><div class="v num">${b.voltage.toFixed(2)}<small>V</small></div><div class="sub">${badge(lvl, lvl === 'good' ? 'OK' : lvl === 'warning' ? 'low' : 'CRITICAL')}</div></div>
          <div class="stat hero"><div class="k">Charge ${b.estimated ? '(from voltage)' : ''}</div><div class="v num">${(b.pct * 100).toFixed(0)}<small>%</small></div>${meter(b.pct, lvl)}</div></div>
        <dl class="kv" style="margin-top:10px">
          <dt>Per cell</dt><dd>${b.cells.length ? b.cells.map((v) => v.toFixed(2)).join(' / ') + ' V' : `${(b.voltage / B.cells).toFixed(2)} V (average)`}</dd>
          <dt>Current</dt><dd>${Number.isFinite(b.current) ? `${Math.abs(b.current).toFixed(1)} A ${b.current < 0 ? 'drawn' : 'charging'}` : '–'}</dd>
          <dt>Watched for</dt><dd>${mmss(up)} (NFR-2: ≥ 30 min per charge)</dd>
          <dt>Time to critical</dt><dd>${Number.isFinite(left) ? `about ${mmss(left)} at the current drain` : 'not enough data yet'}</dd>
          ${dev ? `<dt>Capacity</dt><dd>${B.capacity_ah} Ah · ${B.cells}S · warn ${B.warn_v} V · critical ${B.critical_v} V</dd><dt>Updated</dt><dd>${ago(b.t)}</dd>` : ''}
        </dl>`);
    } else setHTML(this.el.querySelector('#syBat'), `<div class="nodata">No battery data (${esc(cfg.topics.battery.name)}).<br>Nothing reads the LiPo voltage yet; see the guide, section 6.</div>`);

    const c = s.conn;
    const lat = ['scan', 'odom', 'imu'].map((k) => s.topics[k]?.latencyMs).filter(Number.isFinite);
    const worst = lat.length ? Math.max(...lat) : NaN;
    const stLvl = { connected: 'good', connecting: 'warning', error: 'critical', disconnected: 'critical', idle: 'none' }[c.status];
    setHTML(this.el.querySelector('#syLink'), `
      <div style="margin-bottom:8px">${badge(stLvl, c.source === 'demo' ? 'Demo (simulated)' : c.status)}</div>
      <div class="stats"><div class="stat"><div class="k">Telemetry latency</div><div class="v num">${Number.isFinite(worst) ? worst.toFixed(0) : '–'}<small>ms</small></div>
        <div class="sub">${!Number.isFinite(worst) ? '' : worst <= cfg.connection.latency_target_ms ? badge('good', `≤ ${cfg.connection.latency_target_ms} ms`) : badge('serious', `> ${cfg.connection.latency_target_ms} ms`)}</div></div>
        <div class="stat"><div class="k">Round trip</div><div class="v num">${Number.isFinite(c.rttMs) ? c.rttMs.toFixed(0) : '–'}<small>ms</small></div></div></div>
      <dl class="kv" style="margin-top:10px"><dt>rosbridge</dt><dd>${esc(c.url || '–')}</dd>
        ${c.detail ? `<dt>Detail</dt><dd>${esc(c.detail)}</dd>` : ''}
        <dt>Safety</dt><dd>${s.control.estop ? 'E-STOP ON' : s.control.hold ? 'holding' : s.control.override ? 'manual drive' : 'autonomous'}</dd>
        ${dev ? `<dt>Clock offset</dt><dd>${(c.clockOffset * 1000).toFixed(0)} ms (ROS − this PC)</dd><dt>Heartbeat</dt><dd>${esc(cfg.commands.heartbeat.name)} at 2 Hz</dd>` : ''}
      </dl>
      <div class="small muted" style="margin-top:6px">If the link drops, the robot stops within 10 s by itself (NFR-8; needs safety_mux).</div>`);

    setHTML(this.el.querySelector('#syFaults'), faultsHTML(s.faults, dev));

    const e = s.explore;
    setHTML(this.el.querySelector('#syExp'), `<div style="margin-bottom:8px"><b>${esc(e.status ? e.status.replace(/_/g, ' ') : 'not started')}</b></div>
      ${e.history.length ? `<table>${e.history.slice(-8).reverse().map((h) => `<tr><td class="small num">${clock(h.t)}</td><td class="small">${esc(h.status.replace(/_/g, ' '))}</td></tr>`).join('')}</table>` : ''}
      <div class="small muted" style="margin-top:8px">Exits found: ${store.knownExits().length} of ${cfg.mission.expected_exits}</div>`);

    const act = s.mission.activity;
    setHTML(this.el.querySelector('#syAct'), act.length ? `<div class="console" style="height:220px">${act.slice(-80).reverse().map((a) =>
      `<div class="row" style="grid-template-columns:80px 1fr"><span class="muted">${clock(a.t)}</span><span>${esc(a.text)}</span></div>`).join('')}</div>`
      : '<div class="nodata">Nothing yet.</div>');
  }
}
