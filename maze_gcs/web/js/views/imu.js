// =============================================================================
// views/imu.js – IMU tab (BNO055, /imu)
// Heading compass, tilt, acceleration and turn rate, plus the collision check
// of proposal 2.3.1 (sudden deceleration while being told to move).
// =============================================================================

import { TimeChart, css, fitCanvas } from '../widgets/charts.js';
import { esc, setHTML, head, src, badge, clock } from './ui.js';
import { histProxy } from './ui.js';

export class ImuView {
  constructor(app) { this.app = app; }

  mount(el) {
    const { cfg, store } = this.app, H = histProxy(store);
    el.innerHTML = `${head('IMU', 'Inertial measurement unit: which way the robot faces, how it tilts, accelerates and turns.')}
      <div class="grid g3">
        <div class="card"><h2>Heading ${src(cfg, 'imu')}</h2>
          <p class="explain simple-only">0° = the direction the robot faced at the start (+x on the map). Positive = turned left.</p>
          <div id="imCompass" style="height:240px"></div></div>
        <div class="card"><h2>Orientation &amp; motion</h2><div class="stats" id="imStats"></div></div>
        <div class="card"><h2>Collision check</h2>
          <p class="explain simple-only">If the robot suddenly slows down hard while it is being told to drive, it has probably hit something. Limit: ${cfg.mission.max_collisions} per run (NFR-6).</p>
          <div id="imCol"></div></div>
        <div class="card span2"><h2>Deceleration along the driving direction (collision check)</h2>
          <div class="chart" id="imDecel"></div></div>
        <div class="card"><h2>Heading, last 30 s</h2><div class="chart" id="imYaw"></div></div>
        <div class="card span2"><h2>Horizontal acceleration (robot frame)</h2><div class="chart" id="imAcc"></div></div>
        <div class="card"><h2>Turn rate (gyro z)</h2><div class="chart" id="imGyro"></div></div>
        <div class="card dev-only"><h2>Vertical acceleration (gravity)</h2><div class="chart" id="imAz"></div></div>
      </div>`;
    this.el = el;
    const box = el.querySelector('#imCompass'); box.classList.add('canvas-box');
    this.cv = document.createElement('canvas'); box.appendChild(this.cv);
    this.charts = [
      new TimeChart(el.querySelector('#imDecel'), { unit: 'm/s²', min: 0, series: [{ label: 'Deceleration', color: '--s2', data: () => H.decel }],
        threshold: { value: cfg.collision.decel_threshold, label: `collision threshold ${cfg.collision.decel_threshold} m/s²` } }),
      new TimeChart(el.querySelector('#imYaw'), { unit: '°', min: -180, max: 180, zero: false, digits: 0, series: [{ label: 'Heading', color: '--s1', data: () => H.yaw }] }),
      new TimeChart(el.querySelector('#imAcc'), { unit: 'm/s²', symmetric: true, series: [
        { label: 'x (forward)', color: '--s1', data: () => H.ax }, { label: 'y (left)', color: '--s2', data: () => H.ay }] }),
      new TimeChart(el.querySelector('#imGyro'), { unit: 'rad/s', symmetric: true, series: [{ label: 'ω z', color: '--s3', data: () => H.gz }] }),
      new TimeChart(el.querySelector('#imAz'), { unit: 'm/s²', zero: false, series: [{ label: 'z', color: '--s7', data: () => H.az }] }),
    ];
  }

  render() {
    const { store, cfg } = this.app, s = store.s, m = s.imu, dev = this.app.dev();
    this._compass(m);
    this.charts.forEach((c) => c.draw());
    const d = (r) => (Number.isFinite(r) ? (r * 180 / Math.PI).toFixed(1) : '–');
    setHTML(this.el.querySelector('#imStats'), m ? `
      <div class="stat"><div class="k">Heading</div><div class="v num">${d(m.yaw)}<small>°</small></div></div>
      <div class="stat"><div class="k">Turn rate</div><div class="v num">${(m.gz * 180 / Math.PI).toFixed(0)}<small>°/s</small></div></div>
      <div class="stat"><div class="k">Roll (tilt sideways)</div><div class="v num">${d(m.roll)}<small>°</small></div></div>
      <div class="stat"><div class="k">Pitch (tilt fwd/back)</div><div class="v num">${d(m.pitch)}<small>°</small></div></div>
      <div class="stat"><div class="k">Accel forward</div><div class="v num">${m.ax.toFixed(2)}<small>m/s²</small></div></div>
      <div class="stat"><div class="k">Accel left</div><div class="v num">${m.ay.toFixed(2)}<small>m/s²</small></div></div>
      ${dev ? `<div class="stat"><div class="k">Accel z</div><div class="v num">${m.az.toFixed(2)}<small>m/s²</small></div><div class="sub">≈ 9.81 when level</div></div>
      <div class="stat"><div class="k">Gyro x / y (rad/s)</div><div class="v num" style="font-size:15px">${m.gx.toFixed(3)}<br>${m.gy.toFixed(3)}</div></div>
      <div class="stat"><div class="k">Rate</div><div class="v num">${s.topics.imu.hz.toFixed(0)}<small>Hz</small></div></div>` : ''}
      ${m.hasOrientation ? '' : `<div class="small">${badge('warning', 'no orientation')} the IMU message has no orientation (covariance −1)</div>`}`
      : `<div class="nodata">Waiting for ${esc(cfg.topics.imu.name)}</div>`);

    const C = s.collisions;
    setHTML(this.el.querySelector('#imCol'), `<div class="stats"><div class="stat"><div class="k">Collisions this run</div>
      <div class="v">${C.length}<small>max ${cfg.mission.max_collisions}</small></div>
      <div class="sub">${C.length > cfg.mission.max_collisions ? badge('critical', 'over the limit') : C.length ? badge('warning', 'at the limit') : badge('good', 'none')}</div></div></div>
      ${C.length ? `<table style="margin-top:8px">${C.slice(-5).reverse().map((c) => `<tr><td class="small num">${clock(c.t)}</td><td class="small">${esc(c.detail)}${dev ? `<div class="muted">${esc(c.source)}</div>` : ''}</td></tr>`).join('')}</table>` : ''}
      <div class="small muted" style="margin-top:6px">Threshold ${cfg.collision.decel_threshold} m/s², only while commanded faster than ${cfg.collision.min_cmd_speed} m/s (config: collision).</div>`);
  }

  _compass(m) {
    const { ctx, w, h } = fitCanvas(this.cv);
    ctx.clearRect(0, 0, w, h);
    const cx = w / 2, cy = h / 2, R = Math.min(w, h) / 2 - 22;
    ctx.strokeStyle = css('--axis'); ctx.lineWidth = 2; ctx.beginPath(); ctx.arc(cx, cy, R, 0, 7); ctx.stroke();
    ctx.fillStyle = css('--text-2'); ctx.font = '11px system-ui'; ctx.textAlign = 'center'; ctx.textBaseline = 'middle';
    // 0° (start direction) at the right, like +x on the map; + = counter-clockwise
    for (let a = 0; a < 360; a += 30) {
      const t = a * Math.PI / 180, x1 = cx + Math.cos(t) * R, y1 = cy - Math.sin(t) * R;
      ctx.strokeStyle = css('--grid'); ctx.beginPath(); ctx.moveTo(cx + Math.cos(t) * (R - 6), cy - Math.sin(t) * (R - 6)); ctx.lineTo(x1, y1); ctx.stroke();
      if (a % 90 === 0) ctx.fillText(`${a > 180 ? a - 360 : a}°`, cx + Math.cos(t) * (R + 13), cy - Math.sin(t) * (R + 13));
    }
    if (!m || !Number.isFinite(m.yaw)) { ctx.fillText('no heading', cx, cy); return; }
    const t = m.yaw;
    ctx.save(); ctx.translate(cx, cy); ctx.rotate(-t);
    ctx.fillStyle = css('--accent'); ctx.globalAlpha = 0.9;
    ctx.beginPath(); ctx.roundRect(-R * 0.3, -R * 0.25, R * 0.6, R * 0.5, 6); ctx.fill(); ctx.globalAlpha = 1;
    ctx.fillStyle = css('--text-1'); ctx.beginPath(); ctx.moveTo(R * 0.85, 0); ctx.lineTo(R * 0.55, -9); ctx.lineTo(R * 0.55, 9); ctx.fill();
    ctx.strokeStyle = css('--text-1'); ctx.lineWidth = 3; ctx.beginPath(); ctx.moveTo(R * 0.3, 0); ctx.lineTo(R * 0.6, 0); ctx.stroke();
    ctx.restore();
    ctx.fillStyle = css('--text-1'); ctx.font = '700 18px system-ui';
    ctx.fillText(`${(t * 180 / Math.PI).toFixed(0)}°`, cx, cy + R * 0.48);
  }
}
