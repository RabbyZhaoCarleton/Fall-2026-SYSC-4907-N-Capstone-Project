// =============================================================================
// views/ui.js – small formatting helpers shared by the views
// =============================================================================

import { now } from '../store.js';

export const esc = (s) => String(s ?? '').replace(/[&<>"']/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' }[c]));

/** 125 -> "2:05", 3725 -> "1:02:05" */
export function mmss(s) {
  if (!Number.isFinite(s) || s < 0) return '–';
  s = Math.floor(s);
  const h = Math.floor(s / 3600), m = Math.floor((s % 3600) / 60), x = s % 60;
  return h ? `${h}:${String(m).padStart(2, '0')}:${String(x).padStart(2, '0')}` : `${m}:${String(x).padStart(2, '0')}`;
}
/** "3 s ago" from a wall-clock time */
export function ago(t) {
  if (!t) return 'never';
  const d = now() - t;
  if (d < 1.5) return 'just now';
  if (d < 90) return `${d.toFixed(0)} s ago`;
  if (d < 5400) return `${(d / 60).toFixed(0)} min ago`;
  return `${(d / 3600).toFixed(1)} h ago`;
}
export const clock = (t) => new Date(t * 1000).toLocaleTimeString([], { hour12: false });
export const fx = (v, d = 2, unit = '') => (Number.isFinite(v) ? `${v.toFixed(d)}${unit ? ` <small>${unit}</small>` : ''}` : '–');

/** Status badge: colour + dot + word (never colour alone). */
export const badge = (level, text) => `<span class="status ${level}">${esc(text)}</span>`;

/** Health of a topic as a badge. */
export function topicBadge(store, key) {
  const h = store.health(key);
  if (h === 'none') return badge('none', 'no data');
  if (h === 'warning') return badge('warning', `stale ${store.age(key).toFixed(0)} s`);
  return badge('good', 'OK');
}

/** Set innerHTML only if it changed (avoids flicker and keeps text selectable). */
export function setHTML(el, html) { if (el && el._h !== html) { el.innerHTML = html; el._h = html; } }

/** Build a page section: <div class="page-head"><h1>title</h1><p>sub</p></div> + body. */
export const head = (title, sub) => `<div class="page-head"><h1>${title}</h1><p>${sub}</p></div>`;

/** Topic name shown in card titles in Developer mode. */
export const src = (cfg, ...keys) => `<span class="src dev-only">${keys.map((k) => cfg.topics[k]?.name || k).join(' · ')}</span>`;

export function meter(frac, level = '', tick) {
  const f = Math.max(0, Math.min(1, frac || 0));
  return `<div class="meter ${level}"><span style="width:${(f * 100).toFixed(1)}%"></span>${tick !== undefined ? `<i class="tick" style="left:${(tick * 100).toFixed(1)}%"></i>` : ''}</div>`;
}

/**
 * Chart data getters must read store.s.hist when they draw, not when the view
 * is built: Store.reset() (new connection, new demo maze) replaces the
 * histories. This proxy looks the history up on every access.
 */
export const histProxy = (store) => new Proxy({}, { get: (_, k) => store.s.hist[k] });
