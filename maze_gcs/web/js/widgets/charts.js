// =============================================================================
// widgets/charts.js – small canvas helpers shared by the views
//
// TimeChart: a scrolling line chart of one or more TimeSeries ("last 30 s"),
// with a single y axis, recessive grid, 2 px lines, an optional dashed
// threshold line, a legend for 2+ series, and a hover crosshair + tooltip.
// =============================================================================

import { now } from '../store.js';

/** Read a CSS variable (theme colour) once per call. */
export function css(name) {
  return getComputedStyle(document.documentElement).getPropertyValue(name).trim() || '#888';
}

/** Size a canvas to its box at device pixel ratio; returns {ctx, w, h} in CSS px. */
export function fitCanvas(canvas) {
  const r = canvas.getBoundingClientRect();
  const dpr = window.devicePixelRatio || 1;
  const w = Math.max(10, Math.round(r.width)), h = Math.max(10, Math.round(r.height));
  if (canvas.width !== Math.round(w * dpr) || canvas.height !== Math.round(h * dpr)) {
    canvas.width = Math.round(w * dpr); canvas.height = Math.round(h * dpr);
  }
  const ctx = canvas.getContext('2d');
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  return { ctx, w, h };
}

const tip = () => document.getElementById('tooltip');
export function showTip(x, y, html) {
  const t = tip(); t.innerHTML = html; t.hidden = false;
  const r = t.getBoundingClientRect();
  t.style.left = `${Math.min(window.innerWidth - r.width - 8, x + 14)}px`;
  t.style.top = `${Math.min(window.innerHeight - r.height - 8, y + 14)}px`;
}
export function hideTip() { tip().hidden = true; }

/** Pick "nice" tick values between lo and hi. */
export function niceTicks(lo, hi, n = 4) {
  const span = hi - lo || 1;
  const step0 = span / n, mag = 10 ** Math.floor(Math.log10(step0));
  const step = [1, 2, 2.5, 5, 10].map((m) => m * mag).find((s) => span / s <= n + 0.5) || mag * 10;
  const out = [];
  for (let v = Math.ceil(lo / step) * step; v <= hi + 1e-9; v += step) out.push(Math.abs(v) < 1e-12 ? 0 : v);
  return out;
}

export class TimeChart {
  /**
   * @param {HTMLElement} box   element to draw in (gets a canvas + legend)
   * @param {object} o
   *   series:    [{label, color: '--s1', data: () => TimeSeries, dash?}]
   *   window:    seconds shown (default 30)
   *   unit:      unit string for ticks/tooltip
   *   min, max:  fixed y range (else automatic, always including 0 if `zero`)
   *   symmetric: y range symmetric around 0
   *   threshold: {value, label}  dashed reference line (e.g. NFR target)
   *   digits:    decimals in the tooltip
   */
  constructor(box, o) {
    this.o = { window: 30, unit: '', digits: 2, zero: true, ...o };
    box.classList.add('canvas-box');
    if (this.o.series.length > 1) {
      const lg = document.createElement('div'); lg.className = 'chart-legend';
      lg.innerHTML = this.o.series.map((s) => `<span><i style="background:var(${s.color})${s.dash ? ';opacity:.6' : ''}"></i>${s.label}</span>`).join('');
      box.before(lg);
    }
    this.canvas = document.createElement('canvas');
    box.appendChild(this.canvas);
    this.hoverX = null;
    this.canvas.addEventListener('mousemove', (e) => { const r = this.canvas.getBoundingClientRect(); this.hoverX = e.clientX - r.left; this.hoverEv = e; });
    this.canvas.addEventListener('mouseleave', () => { this.hoverX = null; hideTip(); });
  }

  draw() {
    const { ctx, w, h } = fitCanvas(this.canvas);
    const o = this.o, tNow = now(), t0 = tNow - o.window;
    const L = 46, R = 10, T = 8, B = 20;
    const pw = w - L - R, ph = h - T - B;
    ctx.clearRect(0, 0, w, h);

    // y range from visible data
    let lo = Infinity, hi = -Infinity;
    const vis = o.series.map((s) => {
      const d = s.data(); const pts = [];
      for (let i = 0; i < d.t.length; i++) if (d.t[i] >= t0) { pts.push([d.t[i], d.v[i]]); lo = Math.min(lo, d.v[i]); hi = Math.max(hi, d.v[i]); }
      return pts;
    });
    if (o.threshold) { lo = Math.min(lo, o.threshold.value); hi = Math.max(hi, o.threshold.value); }
    if (!Number.isFinite(lo)) { lo = 0; hi = 1; }
    if (o.zero) { lo = Math.min(lo, 0); hi = Math.max(hi, 0); }
    if (o.symmetric) { const m = Math.max(Math.abs(lo), Math.abs(hi)); lo = -m; hi = m; }
    if (o.min !== undefined) lo = o.min;
    if (o.max !== undefined) hi = o.max;
    if (hi - lo < 1e-6) { hi += 0.5; lo -= 0.5; }
    const pad = (hi - lo) * 0.08; if (o.min === undefined) lo -= o.zero && lo === 0 ? 0 : pad; if (o.max === undefined) hi += pad;
    const X = (t) => L + (t - t0) / o.window * pw;
    const Y = (v) => T + (1 - (v - lo) / (hi - lo)) * ph;

    // grid + y ticks
    ctx.font = '11px system-ui, sans-serif'; ctx.textBaseline = 'middle';
    ctx.strokeStyle = css('--grid'); ctx.fillStyle = css('--text-2'); ctx.lineWidth = 1;
    for (const v of niceTicks(lo, hi, Math.max(2, Math.floor(ph / 40)))) {
      const y = Math.round(Y(v)) + 0.5;
      ctx.beginPath(); ctx.moveTo(L, y); ctx.lineTo(L + pw, y); ctx.stroke();
      ctx.textAlign = 'right'; ctx.fillText(fmt(v) + (o.unit && o.unit.length <= 4 ? '' : ''), L - 6, y);
    }
    if (lo < 0 && hi > 0) { ctx.strokeStyle = css('--axis'); const y = Math.round(Y(0)) + 0.5; ctx.beginPath(); ctx.moveTo(L, y); ctx.lineTo(L + pw, y); ctx.stroke(); }
    // x ticks: seconds ago
    ctx.textAlign = 'center'; ctx.textBaseline = 'top'; ctx.fillStyle = css('--text-3');
    for (let s = 0; s <= o.window; s += o.window / 3) ctx.fillText(s === 0 ? 'now' : `-${Math.round(s)}s`, X(tNow - s), T + ph + 5);
    if (o.unit) { ctx.save(); ctx.textAlign = 'left'; ctx.textBaseline = 'top'; ctx.fillStyle = css('--text-3'); ctx.fillText(o.unit, 4, 0); ctx.restore(); }

    // threshold
    if (o.threshold) {
      const y = Y(o.threshold.value);
      ctx.save(); ctx.setLineDash([5, 4]); ctx.strokeStyle = css('--critical'); ctx.lineWidth = 1.5;
      ctx.beginPath(); ctx.moveTo(L, y); ctx.lineTo(L + pw, y); ctx.stroke(); ctx.restore();
      ctx.fillStyle = css('--text-2'); ctx.textAlign = 'right'; ctx.textBaseline = 'bottom';
      ctx.fillText(o.threshold.label, L + pw - 2, y - 2);
    }

    // series
    ctx.save(); ctx.beginPath(); ctx.rect(L, T, pw, ph); ctx.clip();
    o.series.forEach((s, k) => {
      const pts = vis[k]; if (pts.length < 2) return;
      ctx.strokeStyle = css(s.color); ctx.lineWidth = 2; ctx.lineJoin = 'round';
      ctx.setLineDash(s.dash ? [4, 3] : []);
      ctx.beginPath();
      pts.forEach(([t, v], i) => (i ? ctx.lineTo(X(t), Y(v)) : ctx.moveTo(X(t), Y(v))));
      ctx.stroke();
    });
    ctx.restore();

    // hover crosshair + tooltip
    if (this.hoverX !== null && this.hoverX >= L && this.hoverX <= L + pw) {
      const t = t0 + (this.hoverX - L) / pw * o.window;
      ctx.strokeStyle = css('--axis'); ctx.lineWidth = 1; ctx.setLineDash([]);
      ctx.beginPath(); ctx.moveTo(this.hoverX + 0.5, T); ctx.lineTo(this.hoverX + 0.5, T + ph); ctx.stroke();
      const rows = o.series.map((s, k) => {
        const pts = vis[k]; if (!pts.length) return '';
        let best = pts[0]; for (const p of pts) if (Math.abs(p[0] - t) < Math.abs(best[0] - t)) best = p;
        ctx.fillStyle = css(s.color); ctx.beginPath(); ctx.arc(X(best[0]), Y(best[1]), 4, 0, 7); ctx.fill();
        ctx.strokeStyle = css('--surface-1'); ctx.lineWidth = 2; ctx.stroke();
        return `<div class="tt-row"><i style="background:var(${s.color})"></i>${s.label}<b>${best[1].toFixed(o.digits)} ${o.unit}</b></div>`;
      }).join('');
      if (this.hoverEv) showTip(this.hoverEv.clientX, this.hoverEv.clientY, `<div class="muted small">${(tNow - t).toFixed(1)} s ago</div>${rows}`);
    }
  }
}

function fmt(v) {
  const a = Math.abs(v);
  if (a >= 100) return v.toFixed(0);
  if (a >= 10) return v.toFixed(1).replace(/\.0$/, '');
  return v.toFixed(2).replace(/0$/, '').replace(/\.0$/, '');
}
