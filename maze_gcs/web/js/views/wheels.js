// =============================================================================
// views/wheels.js – Wheels & motors tab
//
// Measured wheel speeds: /joint_states (velocity, rad/s) for the four joints
// named in config robot.wheel_joints. Commanded wheel speeds: /cmd_vel run
// through mecanum inverse kinematics (what the ESP32 PID loops are asked to
// do). Shown as surface speed (m/s = rad/s x wheel radius) with direction,
// plus commanded-vs-measured history per wheel (PID tracking).
// =============================================================================

import { WHEEL_KEYS, WHEEL_LABEL, WHEEL_SHORT, wheelsToBody, describeMotion } from '../kinematics.js';
import { TimeChart, css, fitCanvas } from '../widgets/charts.js';
import { esc, setHTML, head, src, badge } from './ui.js';
import { histProxy } from './ui.js';

const WCOL = { front_left: '--s1', front_right: '--s2', rear_left: '--s3', rear_right: '--s7' };
const POS = { front_left: 'grid-column:1;grid-row:1', front_right: 'grid-column:3;grid-row:1', rear_left: 'grid-column:1;grid-row:2', rear_right: 'grid-column:3;grid-row:2' };

export class WheelsView {
  constructor(app) { this.app = app; }

  mount(el) {
    const { cfg, store } = this.app, H = histProxy(store);
    el.innerHTML = `${head('Wheels &amp; motors', 'Speed and direction of each mecanum wheel: what it is told (commanded) and what the encoder measures.')}
      <div class="card" style="margin-bottom:14px"><h2>Live wheel speeds ${src(cfg, 'joint_states', 'cmd_vel')}</h2>
        <p class="explain simple-only">Bars grow right for <b>forward</b>, left for <b>reverse</b>. The thin black mark is the commanded speed; the bar is the measured one. When they match, the motor controller is keeping up. Mecanum patterns: all four forward = straight; diagonal pairs opposite = sliding sideways; left and right opposite = turning on the spot.</p>
        <div class="robot-layout">
          ${WHEEL_KEYS.map((k) => `<div class="wheel-card" style="${POS[k]}" id="wc-${k}"></div>`).join('')}
          <div class="body"><canvas id="whBody" style="width:210px;height:250px"></canvas></div>
        </div>
        <div class="small muted" id="whNote" style="margin-top:10px"></div>
      </div>
      <div class="grid g2">
        <div class="card span2"><h2>Measured wheel speed, last 30 s</h2><div class="chart tall" id="whAll"></div></div>
        ${WHEEL_KEYS.map((k) => `<div class="card"><h2>${WHEEL_LABEL[k]}: commanded vs measured</h2><div class="chart short" id="whc-${k}"></div></div>`).join('')}
        <div class="card"><h2>Robot body velocity ${src(cfg, 'odom')}</h2><div id="whBodyStats"></div></div>
        <div class="card"><h2>Linear velocity (odometry)</h2><div class="chart" id="whLin"></div></div>
        <div class="card dev-only"><h2>Angular velocity (odometry)</h2><div class="chart" id="whAng"></div></div>
        <div class="card dev-only"><h2>Other joints in ${esc(cfg.topics.joint_states.name)}</h2><div id="whExtra"></div></div>
      </div>`;
    this.el = el;
    const r = cfg.robot.wheel_radius;
    const ms = (ts) => ({ t: ts.t, v: ts.v.map((x) => x * r) });   // rad/s -> m/s
    this.charts = [
      new TimeChart(el.querySelector('#whAll'), { unit: 'm/s', symmetric: true, series: WHEEL_KEYS.map((k) => ({ label: WHEEL_LABEL[k], color: WCOL[k], data: () => ms(H.wheelMeas[k]) })) }),
      ...WHEEL_KEYS.map((k) => new TimeChart(el.querySelector(`#whc-${k}`), { unit: 'm/s', symmetric: true, series: [
        { label: 'Measured', color: WCOL[k], data: () => ms(H.wheelMeas[k]) },
        { label: 'Commanded', color: '--text-2', dash: true, data: () => ms(H.wheelCmd[k]) }] })),
      new TimeChart(el.querySelector('#whLin'), { unit: 'm/s', symmetric: true, series: [
        { label: 'vx (forward)', color: '--s1', data: () => H.vx }, { label: 'vy (left)', color: '--s2', data: () => H.vy }] }),
      new TimeChart(el.querySelector('#whAng'), { unit: 'rad/s', symmetric: true, series: [{ label: 'ω (turn left +)', color: '--s3', data: () => H.wz }] }),
    ];
  }

  render() {
    const { store, cfg } = this.app, s = store.s, W = s.wheels, dev = this.app.dev();
    const r = cfg.robot.wheel_radius, maxW = cfg.robot.max_wheel_speed;
    const hasMeas = W.hasMeasured && store.age('joint_states') < 3;
    const meas = WHEEL_KEYS.map((k) => (hasMeas ? W.measured[k] : NaN));
    const cmd = WHEEL_KEYS.map((k) => W.commanded[k] ?? 0);

    WHEEL_KEYS.forEach((k, i) => {
      const m = meas[i], c = cmd[i], v = Number.isFinite(m) ? m : c;
      const dir = Math.abs(v) < 0.2 ? 'Stopped' : v > 0 ? 'Forward' : 'Reverse';
      const arrow = Math.abs(v) < 0.2 ? '■' : v > 0 ? '▲' : '▼';
      const pct = (x) => 50 + Math.max(-50, Math.min(50, x / maxW * 50));
      const fillL = Math.min(50, pct(v)), fillR = Math.max(50, pct(v));
      const err = Number.isFinite(m) ? m - c : NaN;
      setHTML(this.el.querySelector(`#wc-${k}`), `
        <div style="text-align:center;font-size:34px;line-height:1;color:var(${WCOL[k]})">${arrow}</div>
        <div>
          <div class="name">${WHEEL_LABEL[k]} <span class="muted small">${WHEEL_SHORT[k]}</span></div>
          <div class="spd">${(Math.abs(v) * r).toFixed(2)} <small>m/s</small></div>
          <div class="dir">${dir}${Number.isFinite(m) ? '' : ' <span class="muted small">(commanded)</span>'}</div>
          <div class="dirbar"><span class="zero"></span><span class="fill" style="left:${fillL}%;width:${fillR - fillL}%;background:var(${WCOL[k]})"></span>
            <span class="cmd" style="left:calc(${pct(c)}% - 1px)" title="commanded"></span></div>
          <div class="small muted num" style="margin-top:6px">${dev
            ? `meas ${fmt(m)} rad/s · cmd ${c.toFixed(2)} rad/s · ${Number.isFinite(m) ? (m * 60 / (2 * Math.PI)).toFixed(0) : '–'} RPM${Number.isFinite(err) ? ` · err ${err.toFixed(2)}` : ''}`
            : `commanded ${(Math.abs(c) * r).toFixed(2)} m/s ${c > 0.2 ? 'forward' : c < -0.2 ? 'reverse' : ''}`}</div>
        </div>`);
    });
    this._drawBody(Number.isFinite(meas[0]) ? meas : cmd);
    setHTML(this.el.querySelector('#whNote'), hasMeas ? '' :
      `${badge('warning', 'No encoder data')} Nothing on <span class="mono">${esc(cfg.topics.joint_states.name)}</span> with the wheel names ${Object.values(cfg.robot.wheel_joints).map((n) => `<span class="mono">${esc(n)}</span>`).join(', ')}: showing <b>commanded</b> speeds from /cmd_vel. See the guide, section 6, to publish encoder speeds from the ESP32 bridge.`);

    // body velocity
    const fk = Number.isFinite(meas[0]) ? wheelsToBody(meas, cfg.robot) : null;
    const od = s.odom;
    const row = (label, a, b, unit) => `<tr><td>${label}</td><td class="num">${fmt(a)} ${unit}</td>${dev ? `<td class="num">${fmt(b)} ${unit}</td>` : ''}</tr>`;
    setHTML(this.el.querySelector('#whBodyStats'), `
      <div class="doing" style="font-size:14px">${esc(od ? describeMotion(od.vx, od.vy, od.wz) : describeMotion(s.cmd.vx, s.cmd.vy, s.cmd.wz))}</div>
      <table><tr><th></th><th class="num">Odometry</th>${dev ? '<th class="num">From wheels (FK)</th>' : ''}</tr>
      ${row('Forward (vx)', od?.vx, fk?.vx, 'm/s')}${row('Sideways left (vy)', od?.vy, fk?.vy, 'm/s')}${row('Turn rate (ω)', od?.wz, fk?.wz, 'rad/s')}
      <tr><td>Commanded</td><td class="num" colspan="${dev ? 2 : 1}">${s.cmd.vx.toFixed(2)}, ${s.cmd.vy.toFixed(2)} m/s · ${s.cmd.wz.toFixed(2)} rad/s</td></tr></table>
      <div class="small muted" style="margin-top:6px">Cruise speed target: ${cfg.robot.cruise_speed} m/s</div>`);

    if (dev) {
      const ex = Object.entries(W.extra);
      setHTML(this.el.querySelector('#whExtra'), ex.length ? `<table>${ex.map(([n, v]) => `<tr><td class="mono">${esc(n)}</td><td class="num">${fmt(v)} rad/s</td></tr>`).join('')}</table>` : '<div class="nodata">None</div>');
    }
    this.charts.forEach((c) => c.draw());
  }

  /** Top view of the robot: wheels with arrows showing their direction and speed. */
  _drawBody(w) {
    const cv = this.el.querySelector('#whBody'); const { ctx, w: W, h: H } = fitCanvas(cv);
    ctx.clearRect(0, 0, W, H);
    const cx = W / 2, cy = H / 2, bw = 110, bh = 150;
    ctx.fillStyle = css('--surface-3'); ctx.strokeStyle = css('--axis'); ctx.lineWidth = 2;
    ctx.beginPath(); ctx.roundRect(cx - bw / 2, cy - bh / 2, bw, bh, 12); ctx.fill(); ctx.stroke();
    ctx.fillStyle = css('--text-3'); ctx.font = '600 11px system-ui'; ctx.textAlign = 'center';
    ctx.fillText('FRONT', cx, cy - bh / 2 + 16);
    const maxW = this.app.cfg.robot.max_wheel_speed;
    const pos = { front_left: [-1, -1], front_right: [1, -1], rear_left: [-1, 1], rear_right: [1, 1] };
    WHEEL_KEYS.forEach((k, i) => {
      const [sx, sy] = pos[k]; const x = cx + sx * (bw / 2 + 4), y = cy + sy * (bh / 2 - 30);
      // wheel with mecanum rollers (45°)
      ctx.fillStyle = css('--surface-1'); ctx.strokeStyle = css(WCOL[k]); ctx.lineWidth = 2;
      ctx.beginPath(); ctx.roundRect(x - 11, y - 24, 22, 48, 5); ctx.fill(); ctx.stroke();
      ctx.save(); ctx.beginPath(); ctx.rect(x - 11, y - 24, 22, 48); ctx.clip();
      ctx.strokeStyle = css('--axis'); ctx.lineWidth = 2;
      const roll = (k === 'front_left' || k === 'rear_right') ? 1 : -1;
      for (let j = -5; j <= 5; j++) { ctx.beginPath(); ctx.moveTo(x - 12, y + j * 9 - 12 * roll); ctx.lineTo(x + 12, y + j * 9 + 12 * roll); ctx.stroke(); }
      ctx.restore();
      // direction arrow: length = speed
      const v = w[i] || 0, len = Math.min(1, Math.abs(v) / maxW) * 40;
      if (len > 2) {
        const ax = x + sx * 32, dy = v > 0 ? -1 : 1;
        ctx.strokeStyle = css(WCOL[k]); ctx.fillStyle = css(WCOL[k]); ctx.lineWidth = 3;
        ctx.beginPath(); ctx.moveTo(ax, y); ctx.lineTo(ax, y + dy * len); ctx.stroke();
        ctx.beginPath(); ctx.moveTo(ax - 6, y + dy * (len - 2)); ctx.lineTo(ax + 6, y + dy * (len - 2)); ctx.lineTo(ax, y + dy * (len + 8)); ctx.closePath(); ctx.fill();
      }
      ctx.fillStyle = css('--text-2'); ctx.font = '600 11px system-ui';
      ctx.fillText(WHEEL_SHORT[k], x, y + (sy < 0 ? -30 : 38));
    });
  }
}

const fmt = (v) => (Number.isFinite(v) ? v.toFixed(2) : '–');
