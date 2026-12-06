// =============================================================================
// views/lidar.js – LiDAR tab (RPLIDAR C1, /scan)
// Top-down plot of the latest scan around the robot (front = up), the
// nearest wall in each direction, side clearance (NFR-1) and history.
// =============================================================================

import { TimeChart, css, fitCanvas, showTip, hideTip } from '../widgets/charts.js';
import { esc, setHTML, head, src, badge, ago } from './ui.js';
import { histProxy } from './ui.js';

export class LidarView {
  constructor(app) { this.app = app; this.range = 2; }

  mount(el) {
    const { cfg, store } = this.app, H = histProxy(store);
    el.innerHTML = `${head('LiDAR', '2D laser scanner: distance to the walls all around the robot.')}
      <div class="grid g-main">
        <div class="card"><h2>Latest scan (robot's view, front is up) ${src(cfg, 'scan')}</h2>
          <div style="display:flex;gap:8px;align-items:center;margin-bottom:8px"><span class="label">Range</span>
            <div class="seg small" id="ldRange"><button data-r="1">1 m</button><button data-r="2">2 m</button><button data-r="4">4 m</button><button data-r="8">8 m</button></div></div>
          <div id="ldPlot" style="height:520px"></div>
          <div class="legend" style="margin-top:8px"><span><i class="swatch" style="background:var(--s8)"></i>Laser return (a wall)</span><span><i class="swatch" style="background:var(--accent)"></i>Robot</span><span>◆ Nearest wall</span></div>
        </div>
        <div class="grid" style="align-content:start">
          <div class="card"><h2>Nearest wall in each direction</h2>
            <p class="explain simple-only">Shortest distance in each 90° sector around the robot.</p>
            <div class="stats" id="ldSect"></div></div>
          <div class="card"><h2>Side clearance (NFR-1)</h2>
            <p class="explain simple-only">The robot must keep at least 5 cm from the walls on each side in the corridors.</p>
            <div id="ldClear"></div></div>
          <div class="card"><h2>Scanner</h2><div id="ldInfo"></div></div>
        </div>
        <div class="card span-all"><h2>Distance to the nearest wall, last 30 s</h2><div class="chart" id="ldHist"></div></div>
      </div>`;
    this.el = el;
    this.chart = new TimeChart(el.querySelector('#ldHist'), { unit: 'm', min: 0, series: [
      { label: 'Front', color: '--s1', data: () => H.front }, { label: 'Left', color: '--s2', data: () => H.left },
      { label: 'Right', color: '--s3', data: () => H.right }, { label: 'Back', color: '--s4', data: () => H.back }] });
    const seg = el.querySelector('#ldRange');
    const mark = () => seg.querySelectorAll('button').forEach((b) => b.classList.toggle('on', +b.dataset.r === this.range));
    seg.addEventListener('click', (e) => { if (e.target.dataset.r) { this.range = +e.target.dataset.r; mark(); } });
    mark();
    const box = el.querySelector('#ldPlot'); box.classList.add('canvas-box');
    this.cv = document.createElement('canvas'); box.appendChild(this.cv);
    this.cv.addEventListener('mousemove', (e) => { this.mouse = e; });
    this.cv.addEventListener('mouseleave', () => { this.mouse = null; hideTip(); });
  }

  render() {
    const { store, cfg } = this.app, s = store.s, sc = s.scan, dev = this.app.dev();
    this._plot(sc);
    this.chart.draw();
    if (!sc) {
      setHTML(this.el.querySelector('#ldSect'), `<div class="nodata">Waiting for ${esc(cfg.topics.scan.name)}</div>`);
      setHTML(this.el.querySelector('#ldClear'), ''); setHTML(this.el.querySelector('#ldInfo'), '');
      return;
    }
    const tile = (k, label) => {
      const d = sc.sector[k];
      const lvl = !Number.isFinite(d) ? 'none' : d < 0.12 ? 'critical' : d < 0.2 ? 'warning' : 'good';
      return `<div class="stat"><div class="k">${label}</div><div class="v num">${Number.isFinite(d) ? d.toFixed(2) : '> range'}<small>m</small></div><div class="sub">${badge(lvl, lvl === 'critical' ? 'very close' : lvl === 'warning' ? 'close' : lvl === 'none' ? 'open' : 'clear')}</div></div>`;
    };
    setHTML(this.el.querySelector('#ldSect'), tile('front', 'Front') + tile('left', 'Left') + tile('right', 'Right') + tile('back', 'Back'));

    const wid = cfg.robot.footprint[1];
    const L = sc.sector.left, R = sc.sector.right;
    if (Number.isFinite(L) && Number.isFinite(R)) {
      const corridor = L + R, clr = Math.min(L, R) - wid / 2;
      setHTML(this.el.querySelector('#ldClear'), `<div class="stats">
        <div class="stat"><div class="k">Corridor width here</div><div class="v num">${(corridor * 100).toFixed(0)}<small>cm</small></div></div>
        <div class="stat"><div class="k">Smallest side gap</div><div class="v num">${(clr * 100).toFixed(0)}<small>cm</small></div>
          <div class="sub">${clr >= 0.05 ? badge('good', '≥ 5 cm') : badge('critical', '< 5 cm')}</div></div></div>
        <div class="small muted" style="margin-top:6px">Robot width ${(wid * 100).toFixed(0)} cm. Corridor = nearest left + nearest right.</div>`);
    } else setHTML(this.el.querySelector('#ldClear'), '<div class="nodata">Not in a corridor (one side is open).</div>');

    const st = s.topics.scan;
    const deg = (r) => (r * 180 / Math.PI).toFixed(1);
    setHTML(this.el.querySelector('#ldInfo'), `<dl class="kv">
      <dt>Scan rate</dt><dd>${st.hz.toFixed(1)} Hz ${dev ? `(GUI receives at most every ${cfg.topics.scan.throttle_ms} ms)` : ''}</dd>
      <dt>Valid returns</dt><dd>${sc.valid} of ${sc.ranges.length}</dd>
      <dt>Nearest wall</dt><dd>${sc.minR.toFixed(3)} m at ${deg(sc.minA)}° (${sc.minA > 0 ? 'left' : 'right'} of front)</dd>
      ${dev ? `<dt>Angles</dt><dd>${deg(sc.angle_min)}° … ${deg(sc.angle_max)}°, step ${deg(sc.angle_increment)}°</dd>
      <dt>Range limits</dt><dd>${sc.range_min} … ${sc.range_max} m</dd><dt>Frame</dt><dd>${esc(sc.header?.frame_id)}</dd>
      <dt>Latency</dt><dd>${Number.isFinite(st.latencyMs) ? st.latencyMs.toFixed(0) + ' ms' : '–'}</dd>` : ''}
      <dt>Last scan</dt><dd>${ago(sc.t)}</dd></dl>`);
  }

  _plot(sc) {
    const { ctx, w, h } = fitCanvas(this.cv);
    ctx.clearRect(0, 0, w, h);
    const cx = w / 2, cy = h / 2, R = Math.min(w, h) / 2 - 18, k = R / this.range;
    // range rings
    ctx.strokeStyle = css('--grid'); ctx.fillStyle = css('--text-3'); ctx.font = '11px system-ui'; ctx.lineWidth = 1;
    const step = this.range <= 1 ? 0.25 : this.range <= 2 ? 0.5 : this.range <= 4 ? 1 : 2;
    for (let r = step; r <= this.range + 1e-6; r += step) {
      ctx.beginPath(); ctx.arc(cx, cy, r * k, 0, 7); ctx.stroke();
      ctx.textAlign = 'left'; ctx.fillText(`${r} m`, cx + Math.sin(0.5) * r * k + 3, cy - Math.cos(0.5) * r * k - 3);
    }
    // sector boundaries (±45°, ±135°)
    ctx.setLineDash([3, 4]);
    for (const a of [45, 135, 225, 315]) {
      const t = a * Math.PI / 180; ctx.beginPath(); ctx.moveTo(cx, cy); ctx.lineTo(cx + Math.sin(t) * R, cy - Math.cos(t) * R); ctx.stroke();
    }
    ctx.setLineDash([]);
    ctx.fillStyle = css('--text-2'); ctx.textAlign = 'center';
    ctx.fillText('FRONT', cx, 12); ctx.fillText('BACK', cx, h - 4);
    ctx.textAlign = 'left'; ctx.fillText('LEFT', 4, cy - 4); ctx.textAlign = 'right'; ctx.fillText('RIGHT', w - 4, cy - 4);
    // robot footprint
    const [len, wid] = this.app.cfg.robot.footprint;
    ctx.fillStyle = css('--accent'); ctx.globalAlpha = 0.85;
    ctx.beginPath(); ctx.roundRect(cx - wid / 2 * k, cy - len / 2 * k, wid * k, len * k, 4); ctx.fill(); ctx.globalAlpha = 1;
    ctx.fillStyle = '#fff'; ctx.beginPath(); ctx.moveTo(cx, cy - len / 2 * k + 3); ctx.lineTo(cx - 6, cy - len / 2 * k + 13); ctx.lineTo(cx + 6, cy - len / 2 * k + 13); ctx.fill();
    if (!sc) { ctx.fillStyle = css('--text-3'); ctx.textAlign = 'center'; ctx.fillText('No scan data', cx, cy + R / 2); return; }
    // points: robot frame angle a (0 = front, + = left) -> screen (front up, left = left)
    ctx.fillStyle = css('--s8');
    const P = (r, a) => [cx - Math.sin(a) * r * k, cy - Math.cos(a) * r * k];
    let hover = null;
    for (let i = 0; i < sc.ranges.length; i++) {
      const r = sc.ranges[i]; if (!(r >= sc.range_min && r <= sc.range_max) || r > this.range * 1.05) continue;
      const [x, y] = P(r, sc.angle_min + i * sc.angle_increment);
      ctx.fillRect(x - 2, y - 2, 4, 4);
      if (this.mouse) { const b = this.cv.getBoundingClientRect(); const d = Math.hypot(this.mouse.clientX - b.left - x, this.mouse.clientY - b.top - y); if (d < 8 && (!hover || d < hover.d)) hover = { d, r, a: sc.angle_min + i * sc.angle_increment }; }
    }
    if (Number.isFinite(sc.minR) && sc.minR <= this.range) {
      const [x, y] = P(sc.minR, sc.minA);
      ctx.fillStyle = css('--text-1'); ctx.beginPath(); ctx.moveTo(x, y - 7); ctx.lineTo(x + 7, y); ctx.lineTo(x, y + 7); ctx.lineTo(x - 7, y); ctx.fill();
      ctx.font = '600 12px system-ui'; ctx.textAlign = 'left'; ctx.fillText(`${sc.minR.toFixed(2)} m`, x + 10, y + 4);
    }
    if (hover) showTip(this.mouse.clientX, this.mouse.clientY, `<b>${hover.r.toFixed(3)} m</b><br>${(hover.a * 180 / Math.PI).toFixed(1)}° from front`);
    else if (this.mouse) hideTip();
  }
}
