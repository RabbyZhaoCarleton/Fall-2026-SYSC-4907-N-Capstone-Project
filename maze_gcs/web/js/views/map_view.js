// =============================================================================
// views/map_view.js – the explored maze (FR-3, FR-10)
//
// Draws, in the map frame (x right, y up, metres):
//   occupancy grid from /map (unknown / free / wall), optional costmap,
//   frontiers, the planned delivery route (/delivery/plan_path, dashed), the
//   route being driven now (/plan), the trail the robot has driven, exits
//   (named bins), objects (colour = their exit), the LiDAR points, the robot.
// Pan by dragging, zoom with the wheel or +/-, "fit" re-centres, "follow"
// keeps the robot in view. Used twice: full size on the Maze map tab and
// compact on the Overview.
// =============================================================================

import { css, fitCanvas, showTip, hideTip } from '../widgets/charts.js';
import { OBJ_NAME } from '../store.js';

export const EXIT_COLORS = ['--s1', '--s2', '--s3', '--s7', '--s5', '--s6', '--s4', '--s8'];
/** Exit -> colour slot, by sorted id so a colour always means the same exit. */
export function exitColor(store, exitId) {
  const ids = [...new Set([...store.knownExits().map((e) => e.id), ...store.s.objects.map((o) => o.exit_id)])].sort();
  const i = ids.indexOf(exitId);
  return EXIT_COLORS[(i < 0 ? 0 : i) % EXIT_COLORS.length];
}

export const LAYERS = [
  { key: 'map', label: 'Explored map', on: true, sw: '--map-free' },
  { key: 'costmap', label: 'Cost map', on: false, sw: '--serious' },
  { key: 'frontiers', label: 'Frontiers', on: true, sw: '--s7' },
  { key: 'plan', label: 'Planned delivery route', on: true, sw: '--s4' },
  { key: 'nav', label: 'Current route', on: true, sw: '--accent' },
  { key: 'trail', label: 'Driven path', on: true, sw: '--s3' },
  { key: 'scan', label: 'LiDAR points', on: true, sw: '--s8' },
  { key: 'exits', label: 'Exits', on: true, sw: '--s1' },
  { key: 'objects', label: 'Objects', on: true, sw: '--s2' },
  { key: 'grid', label: '0.5 m grid', on: false, sw: '--axis' },
];

export class MapView {
  constructor(box, store, opts = {}) {
    this.store = store;
    this.opts = opts;
    this.layers = Object.fromEntries(LAYERS.map((l) => [l.key, l.on]));
    box.classList.add('canvas-box', 'map-box');
    if (opts.compact) box.classList.add('compact');
    box.innerHTML = `
      <div class="map-tools">
        <button data-a="in" title="Zoom in">+</button>
        <button data-a="out" title="Zoom out">−</button>
        <button data-a="fit" title="Fit the map">⤢</button>
        <button data-a="follow" title="Follow the robot">◎</button>
      </div>
      <div class="map-hover" hidden></div>`;
    this.canvas = document.createElement('canvas');
    box.appendChild(this.canvas);
    this.hoverEl = box.querySelector('.map-hover');
    this.view = null;           // {cx, cy, scale(px per m)}
    this.follow = false;
    this.gridImg = null; this.gridVersion = -1;
    this.costImg = null; this.costVersion = -1;

    box.querySelector('.map-tools').addEventListener('click', (e) => {
      const a = e.target.dataset.a; if (!a || !this.view) return;
      if (a === 'in') this.view.scale *= 1.3;
      if (a === 'out') this.view.scale /= 1.3;
      if (a === 'fit') { this.follow = false; this.view = null; }
      if (a === 'follow') this.follow = !this.follow;
      e.target.parentElement.querySelector('[data-a=follow]').style.background = this.follow ? 'var(--accent)' : '';
    });
    let drag = null;
    this.canvas.addEventListener('mousedown', (e) => { drag = { x: e.clientX, y: e.clientY }; this.follow = false; });
    window.addEventListener('mouseup', () => { drag = null; });
    this.canvas.addEventListener('mousemove', (e) => {
      if (drag && this.view) {
        this.view.cx -= (e.clientX - drag.x) / this.view.scale;
        this.view.cy += (e.clientY - drag.y) / this.view.scale;
        drag = { x: e.clientX, y: e.clientY };
      }
      const r = this.canvas.getBoundingClientRect();
      this.mouse = { x: e.clientX - r.left, y: e.clientY - r.top, cx: e.clientX, cy: e.clientY };
    });
    this.canvas.addEventListener('mouseleave', () => { this.mouse = null; hideTip(); this.hoverEl.hidden = true; });
    this.canvas.addEventListener('wheel', (e) => {
      if (!this.view) return; e.preventDefault();
      const r = this.canvas.getBoundingClientRect();
      const before = this.toMap(e.clientX - r.left, e.clientY - r.top);
      this.view.scale *= e.deltaY < 0 ? 1.15 : 1 / 1.15;
      this.view.scale = Math.max(20, Math.min(2000, this.view.scale));
      const after = this.toMap(e.clientX - r.left, e.clientY - r.top);
      this.view.cx += before.x - after.x; this.view.cy += before.y - after.y;
    }, { passive: false });
  }

  toScreen(x, y) { return { x: this.w / 2 + (x - this.view.cx) * this.view.scale, y: this.h / 2 - (y - this.view.cy) * this.view.scale }; }
  toMap(px, py) { return { x: this.view.cx + (px - this.w / 2) / this.view.scale, y: this.view.cy - (py - this.h / 2) / this.view.scale }; }

  /** Turn an OccupancyGrid into an image (only when it changes). */
  _gridImage(g, kind) {
    const c = document.createElement('canvas'); c.width = g.w; c.height = g.h;
    const ctx = c.getContext('2d'); const img = ctx.createImageData(g.w, g.h);
    const hex = (v) => { const s = css(v).replace('#', ''); return [parseInt(s.slice(0, 2), 16), parseInt(s.slice(2, 4), 16), parseInt(s.slice(4, 6), 16)]; };
    const U = hex('--map-unknown'), F = hex('--map-free'), W = hex('--map-wall'), C = hex('--serious'), K = hex('--critical');
    for (let y = 0; y < g.h; y++) for (let x = 0; x < g.w; x++) {
      const v = g.data[y * g.w + x], o = ((g.h - 1 - y) * g.w + x) * 4;   // flip: row 0 is the bottom
      let col, a = 255;
      if (kind === 'cost') {
        if (v <= 0) { a = 0; col = U; } else if (v >= 99) { col = K; a = 150; } else { col = C; a = Math.round(40 + v * 1.3); }
      } else col = v < 0 ? U : v >= 65 ? W : v > 25 ? [(F[0] + W[0]) / 2, (F[1] + W[1]) / 2, (F[2] + W[2]) / 2] : F;
      img.data[o] = col[0]; img.data[o + 1] = col[1]; img.data[o + 2] = col[2]; img.data[o + 3] = a;
    }
    ctx.putImageData(img, 0, 0);
    return c;
  }

  _fit() {
    const s = this.store.s, g = s.map;
    let x0, x1, y0, y1;
    if (g && g.counts && g.counts.free + g.counts.occ > 0) {
      // bounding box of known cells
      x0 = Infinity; x1 = -Infinity; y0 = Infinity; y1 = -Infinity;
      for (let y = 0; y < g.h; y++) for (let x = 0; x < g.w; x++) if (g.data[y * g.w + x] >= 0) {
        x0 = Math.min(x0, x); x1 = Math.max(x1, x); y0 = Math.min(y0, y); y1 = Math.max(y1, y);
      }
      [x0, x1, y0, y1] = [g.ox + x0 * g.res, g.ox + (x1 + 1) * g.res, g.oy + y0 * g.res, g.oy + (y1 + 1) * g.res];
      // a little margin, and never zoom in closer than a 2 m wide view
      const pad = 0.3; x0 -= pad; y0 -= pad; x1 += pad; y1 += pad;
      const mx = (x0 + x1) / 2, my = (y0 + y1) / 2;
      if (x1 - x0 < 2) { x0 = mx - 1; x1 = mx + 1; }
      if (y1 - y0 < 2) { y0 = my - 1; y1 = my + 1; }
    } else if (s.pose) { x0 = s.pose.x - 1.5; x1 = s.pose.x + 1.5; y0 = s.pose.y - 1.5; y1 = s.pose.y + 1.5; }
    else { x0 = -0.5; x1 = 3; y0 = -0.5; y1 = 3; }
    const scale = Math.min(this.w / (x1 - x0), this.h / (y1 - y0)) * 0.92;
    this.view = { cx: (x0 + x1) / 2, cy: (y0 + y1) / 2, scale, auto: true };
  }

  draw() {
    const { ctx, w, h } = fitCanvas(this.canvas);
    this.w = w; this.h = h;
    const s = this.store.s, L = this.layers;
    if (!this.view || (this.view.auto && !this.mouse)) this._fit();
    if (this.follow && s.pose) { this.view.cx = s.pose.x; this.view.cy = s.pose.y; this.view.auto = false; }
    if (this.mouse) this.view.auto = false;
    ctx.fillStyle = css('--map-unknown'); ctx.fillRect(0, 0, w, h);
    const P = (x, y) => this.toScreen(x, y);
    const sc = this.view.scale;

    // occupancy grid + costmap
    const g = s.map;
    const themeKey = document.documentElement.dataset.theme;
    if (g && L.map) {
      if (g.version !== this.gridVersion || themeKey !== this.gridTheme) { this.gridImg = this._gridImage(g, 'map'); this.gridVersion = g.version; this.gridTheme = themeKey; }
      this._blit(ctx, this.gridImg, g);
    }
    if (s.costmap && L.costmap) {
      if (s.costmap.version !== this.costVersion) { this.costImg = this._gridImage(s.costmap, 'cost'); this.costVersion = s.costmap.version; }
      this._blit(ctx, this.costImg, s.costmap);
    }
    if (L.grid) {
      ctx.strokeStyle = css('--axis'); ctx.globalAlpha = 0.35; ctx.lineWidth = 1;
      const a = this.toMap(0, h), b = this.toMap(w, 0);
      for (let x = Math.floor(a.x / 0.5) * 0.5 - 0.25; x < b.x; x += 0.5) { const p = P(x, 0); ctx.beginPath(); ctx.moveTo(p.x, 0); ctx.lineTo(p.x, h); ctx.stroke(); }
      for (let y = Math.floor(a.y / 0.5) * 0.5 - 0.25; y < b.y; y += 0.5) { const p = P(0, y); ctx.beginPath(); ctx.moveTo(0, p.y); ctx.lineTo(w, p.y); ctx.stroke(); }
      ctx.globalAlpha = 1;
    }
    if (!g) {
      ctx.fillStyle = css('--text-3'); ctx.font = '13px system-ui'; ctx.textAlign = 'center';
      ctx.fillText('No map yet: waiting for ' + this.store.cfg.topics.map.name, w / 2, h / 2);
    }

    // frontiers (purple, as in proposal Figure 3)
    if (L.frontiers) {
      for (const f of s.frontiers) {
        ctx.fillStyle = css(f.state === 2 ? '--text-3' : '--s7');
        const r = Math.max(1.5, 0.025 * sc);
        for (const [x, y] of f.points) { const p = P(x, y); ctx.fillRect(p.x - r, p.y - r, 2 * r, 2 * r); }
      }
    }
    const line = (pts, color, width, dash) => {
      if (pts.length < 2) return;
      ctx.strokeStyle = css(color); ctx.lineWidth = width; ctx.setLineDash(dash || []); ctx.lineJoin = 'round'; ctx.lineCap = 'round';
      ctx.beginPath(); pts.forEach(([x, y], i) => { const p = P(x, y); i ? ctx.lineTo(p.x, p.y) : ctx.moveTo(p.x, p.y); }); ctx.stroke();
      ctx.setLineDash([]);
    };
    if (L.trail) { ctx.globalAlpha = 0.55; line(s.trail, '--s3', 2); ctx.globalAlpha = 1; }
    if (L.plan) line(s.planPath, '--s4', 2.5, [7, 6]);
    if (L.nav) line(s.navPath, '--accent', 3);

    // start / entrance marker at the map origin (proposal 2.3.1: robot starts at (0, 0))
    { const p = P(0, 0); ctx.strokeStyle = css('--text-2'); ctx.lineWidth = 1.5; ctx.setLineDash([3, 3]);
      ctx.strokeRect(p.x - 0.22 * sc, p.y - 0.22 * sc, 0.44 * sc, 0.44 * sc); ctx.setLineDash([]);
      if (!this.opts.compact || sc > 80) { ctx.fillStyle = css('--text-2'); ctx.font = '11px system-ui'; ctx.textAlign = 'center'; ctx.fillText('START', p.x, p.y - 0.22 * sc - 5); } }

    // LiDAR points, transformed into the map with the robot pose
    if (L.scan && s.scan && s.pose) {
      const sc2 = s.scan, ps = s.pose; ctx.fillStyle = css('--s8');
      for (let i = 0; i < sc2.ranges.length; i += 1) {
        const r = sc2.ranges[i]; if (!(r >= sc2.range_min && r <= sc2.range_max)) continue;
        const a = ps.yaw + sc2.angle_min + i * sc2.angle_increment;
        const p = P(ps.x + r * Math.cos(a), ps.y + r * Math.sin(a));
        ctx.fillRect(p.x - 1.5, p.y - 1.5, 3, 3);
      }
    }

    // exits
    const exits = this.store.knownExits();
    if (L.exits) for (const e of exits) {
      const p = P(e.x, e.y), col = css(exitColor(this.store, e.id));
      ctx.fillStyle = col; ctx.strokeStyle = css('--surface-1'); ctx.lineWidth = 2;
      ctx.beginPath(); ctx.roundRect(p.x - 9, p.y - 9, 18, 18, 4); ctx.fill(); ctx.stroke();
      ctx.fillStyle = '#fff'; ctx.font = 'bold 11px system-ui'; ctx.textAlign = 'center'; ctx.textBaseline = 'middle';
      ctx.fillText('⇥', p.x, p.y + 1);
      ctx.fillStyle = css('--text-1'); ctx.font = '600 12px system-ui'; ctx.textBaseline = 'bottom';
      ctx.fillText(e.id, p.x, p.y - 12);
    }
    // objects: colour = the exit they belong to
    if (L.objects) for (const o of s.objects) {
      const p = P(o.x, o.y), col = css(exitColor(this.store, o.exit_id));
      const r = Math.max(4, Math.min(8, 0.035 * sc));
      ctx.fillStyle = col; ctx.strokeStyle = css('--surface-1'); ctx.lineWidth = 2;
      ctx.beginPath(); ctx.arc(p.x, p.y, r, 0, 7); ctx.fill(); ctx.stroke();
      if (o.state === 2) { ctx.strokeStyle = css('--good'); ctx.lineWidth = 2; ctx.beginPath(); ctx.arc(p.x, p.y, r + 3, 0, 7); ctx.stroke(); }
      if (o.state === 3) { ctx.strokeStyle = css('--critical'); ctx.lineWidth = 2; ctx.beginPath(); ctx.moveTo(p.x - r, p.y - r); ctx.lineTo(p.x + r, p.y + r); ctx.stroke(); }
    }

    // robot (footprint + heading)
    if (s.pose) {
      const [len, wid] = this.store.cfg.robot.footprint;
      const p = P(s.pose.x, s.pose.y);
      ctx.save(); ctx.translate(p.x, p.y); ctx.rotate(-s.pose.yaw);
      ctx.fillStyle = css('--accent'); ctx.globalAlpha = 0.9; ctx.strokeStyle = '#fff'; ctx.lineWidth = 2;
      ctx.beginPath(); ctx.roundRect(-len / 2 * sc, -wid / 2 * sc, len * sc, wid * sc, Math.max(2, 0.03 * sc)); ctx.fill(); ctx.stroke();
      ctx.globalAlpha = 1; ctx.fillStyle = '#fff';
      const a = Math.max(6, len * 0.35 * sc);
      ctx.beginPath(); ctx.moveTo(a, 0); ctx.lineTo(-a * 0.35, a * 0.55); ctx.lineTo(-a * 0.35, -a * 0.55); ctx.closePath(); ctx.fill();
      if (s.control.estop) { ctx.strokeStyle = css('--critical'); ctx.lineWidth = 3; ctx.beginPath(); ctx.arc(0, 0, len * 0.75 * sc, 0, 7); ctx.stroke(); }
      ctx.restore();
    }

    // scale bar
    { const m = sc > 150 ? 0.25 : sc > 60 ? 0.5 : 1, px = m * sc, x = w - 20 - px, y = h - 16;
      ctx.strokeStyle = css('--text-1'); ctx.lineWidth = 2; ctx.beginPath(); ctx.moveTo(x, y); ctx.lineTo(x + px, y); ctx.moveTo(x, y - 4); ctx.lineTo(x, y + 4); ctx.moveTo(x + px, y - 4); ctx.lineTo(x + px, y + 4); ctx.stroke();
      ctx.fillStyle = css('--text-1'); ctx.font = '11px system-ui'; ctx.textAlign = 'center'; ctx.textBaseline = 'bottom'; ctx.fillText(m < 1 ? `${m * 100} cm` : '1 m', x + px / 2, y - 5); }

    this._hover(exits);
  }

  _blit(ctx, img, g) {
    const tl = this.toScreen(g.ox, g.oy + g.h * g.res);
    ctx.imageSmoothingEnabled = false;
    ctx.drawImage(img, tl.x, tl.y, g.w * g.res * this.view.scale, g.h * g.res * this.view.scale);
  }

  _hover(exits) {
    if (!this.mouse) return;
    const s = this.store.s, m = this.toMap(this.mouse.x, this.mouse.y);
    let cell = '';
    if (s.map) {
      const g = s.map, gx = Math.floor((m.x - g.ox) / g.res), gy = Math.floor((m.y - g.oy) / g.res);
      if (gx >= 0 && gy >= 0 && gx < g.w && gy < g.h) {
        const v = g.data[gy * g.w + gx];
        cell = ` · ${v < 0 ? 'unknown' : v >= 65 ? 'wall' : 'free'}${document.body.classList.contains('mode-dev') ? ` (cell ${gx},${gy} = ${v})` : ''}`;
      }
    }
    this.hoverEl.hidden = false;
    this.hoverEl.textContent = `x ${m.x.toFixed(2)} m, y ${m.y.toFixed(2)} m${cell}`;
    // tooltip for the nearest object / exit / robot
    const near = (x, y) => Math.hypot(x - m.x, y - m.y) * this.view.scale < 12;
    const o = s.objects.find((ob) => near(ob.x, ob.y));
    const e = exits.find((ex) => near(ex.x, ex.y));
    if (o) showTip(this.mouse.cx, this.mouse.cy, `<b>${o.id}</b><br>${o.object_class} → ${o.exit_id}<br>${OBJ_NAME[o.state] || o.state}`);
    else if (e) showTip(this.mouse.cx, this.mouse.cy, `<b>${e.id}</b><br>exit at (${e.x.toFixed(2)}, ${e.y.toFixed(2)})`);
    else if (s.pose && near(s.pose.x, s.pose.y)) showTip(this.mouse.cx, this.mouse.cy, `<b>Robot</b><br>(${s.pose.x.toFixed(2)}, ${s.pose.y.toFixed(2)}) · ${(s.pose.yaw * 180 / Math.PI).toFixed(0)}°<br><span class="muted">${s.pose.source}</span>`);
    else hideTip();
  }
}
