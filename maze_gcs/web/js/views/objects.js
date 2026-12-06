// =============================================================================
// views/objects.js – Objects & queue tab
//
// Objects (/delivery/objects): which are delivered, being carried, waiting,
// failed. Queue (/delivery/plan): the global planner's order, step by step,
// with estimated times. Timing: first delivery (includes exploration) vs the
// mean of later deliveries (proposal 2.7, target ≥ 30% faster).
// =============================================================================

import { OBJ, OBJ_NAME, STEP_NAME, PLAN_STATUS } from '../store.js';
import { exitColor } from './map_view.js';
import { esc, setHTML, head, src, mmss, badge, meter, ago } from './ui.js';

const STATE_BADGE = ['none', 'good', 'good', 'critical'];

export class ObjectsView {
  constructor(app) { this.app = app; }

  mount(el) {
    const cfg = this.app.cfg;
    el.innerHTML = `${head('Objects &amp; delivery queue', 'Every object, where it has to go, and the order the robot will deliver them in.')}
      <div class="stats" id="obCounts" style="margin-bottom:14px"></div>
      <div class="grid g2">
        <div class="card span2"><h2>Objects ${src(cfg, 'delivery_objects')}</h2>
          <p class="explain simple-only">Objects start at the entrance. The camera classifies each one by colour, shape and size, which decides its exit. The robot carries one at a time.</p>
          <div id="obList"></div></div>
        <div class="card"><h2>Delivery queue (next steps) ${src(cfg, 'delivery_plan')}</h2>
          <p class="explain simple-only">The global planner picks the fastest order. It replans before every trip, so this list can change.</p>
          <div id="obQueue"></div></div>
        <div class="card"><h2>Plan summary</h2><div id="obPlan"></div>
          <div class="hr"></div><h2>Delivery times</h2>
          <p class="explain simple-only">The first delivery includes exploring the maze. Later ones reuse the map, so they should be at least 30% faster (proposal 2.7).</p>
          <div id="obTiming"></div></div>
      </div>`;
    this.el = el;
  }

  render() {
    const { store } = this.app, s = store.s, dev = this.app.dev();
    const n = store.objectCounts();
    setHTML(this.el.querySelector('#obCounts'), `
      <div class="stat hero"><div class="k">Delivered</div><div class="v">${n.delivered}<small>/ ${n.total}</small></div>${meter(n.total ? n.delivered / n.total : 0, 'good')}</div>
      <div class="stat hero"><div class="k">Being carried</div><div class="v">${n.carried}</div></div>
      <div class="stat hero"><div class="k">Waiting at entrance</div><div class="v">${n.waiting}</div></div>
      <div class="stat hero"><div class="k">Failed</div><div class="v">${n.failed}</div></div>`);

    // object list, in delivery-relevant order: carried, waiting (queue order), delivered, failed
    const plan = s.plan;
    const queuePos = {};
    if (plan) plan.steps.forEach((st) => { if (st.object_id && !(st.object_id in queuePos)) queuePos[st.object_id] = st.trip; });
    const deliveredAt = Object.fromEntries(s.mission.deliveries.map((d, i) => [d.id, { i, t: d.t }]));
    const order = { 1: 0, 0: 1, 2: 2, 3: 3 };
    const objs = [...s.objects].sort((a, b) => order[a.state] - order[b.state] || (queuePos[a.id] ?? 99) - (queuePos[b.id] ?? 99) || a.id.localeCompare(b.id));
    setHTML(this.el.querySelector('#obList'), objs.length ? `<div class="table-wrap"><table>
      <tr><th>Object</th><th>Class</th><th>Goes to</th><th>State</th><th class="num">Queue</th><th class="num">Delivered at</th>${dev ? '<th class="num">Pose (m)</th>' : ''}</tr>
      ${objs.map((o) => {
        const d = deliveredAt[o.id];
        const q = o.state === OBJ.WAITING || o.state === OBJ.CARRIED ? (queuePos[o.id] !== undefined ? `trip ${queuePos[o.id] + 1}` : '–') : '';
        return `<tr class="${o.state === OBJ.CARRIED ? 'current' : o.state === OBJ.DELIVERED ? 'done' : ''}">
          <td><b>${esc(o.id)}</b></td><td>${esc(o.object_class)}</td>
          <td><span class="chip"><i class="swatch" style="background:var(${exitColor(store, o.exit_id)})"></i>${esc(o.exit_id)}</span></td>
          <td>${o.state === OBJ.WAITING ? badge('none', 'Waiting') : badge(STATE_BADGE[o.state], OBJ_NAME[o.state])}</td>
          <td class="num">${q}</td>
          <td class="num">${d ? `#${d.i + 1} · ${mmss(d.t - s.mission.start)}` : ''}</td>
          ${dev ? `<td class="num">${o.x.toFixed(2)}, ${o.y.toFixed(2)}</td>` : ''}</tr>`;
      }).join('')}</table></div>`
      : `<div class="nodata">No objects yet. They appear once exploration is done and the camera has classified them.<br><span class="mono small">${esc(this.app.cfg.topics.delivery_objects.name)}</span></div>`);

    // queue = plan steps
    if (plan && plan.steps.length) {
      const trips = {};
      plan.steps.forEach((st) => (trips[st.trip] = trips[st.trip] || []).push(st));
      const rows = Object.entries(trips).map(([trip, steps], ti) => {
        const head = `<tr><td colspan="${dev ? 5 : 4}" style="padding-top:10px"><b>Trip ${+trip + 1}</b> <span class="muted small">${esc(steps.find((x) => x.object_id)?.object_id || '')} → ${esc(steps.find((x) => x.exit_id)?.exit_id || '')}</span></td></tr>`;
        return head + steps.map((st, i) => `<tr class="${ti === 0 && i === 0 ? 'current' : ''}">
          <td>${STEP_NAME[st.action] || st.action}</td>
          <td>${esc(st.action === 2 || st.action === 3 ? st.exit_id : st.object_id)}</td>
          <td class="num">${st.distance > 0 ? `${st.distance.toFixed(1)} m` : ''}</td>
          <td class="num">${st.duration.toFixed(0)} s</td>
          ${dev ? `<td class="num small">${st.target.position.x.toFixed(2)}, ${st.target.position.y.toFixed(2)}</td>` : ''}</tr>`).join('');
      }).join('');
      setHTML(this.el.querySelector('#obQueue'), `<div class="table-wrap"><table>
        <tr><th>Step</th><th>What</th><th class="num">Drive</th><th class="num">Est. time</th>${dev ? '<th class="num">Goal (x, y)</th>' : ''}</tr>${rows}</table></div>`);
    } else {
      setHTML(this.el.querySelector('#obQueue'), `<div class="nodata">${plan ? esc(plan.message || 'Nothing left to deliver.') : 'No plan yet.'}</div>`);
    }

    if (plan) {
      const st = PLAN_STATUS[plan.status] || plan.status;
      const lvl = { OK: 'good', PARTIAL: 'warning', NOTHING_TO_DO: 'good', NO_PLAN: 'critical' }[st] || 'none';
      setHTML(this.el.querySelector('#obPlan'), `
        <div style="margin-bottom:8px">${badge(lvl, st.replace(/_/g, ' '))} <span class="muted small">${esc(plan.message)}</span></div>
        <div class="stats">
          <div class="stat"><div class="k">Time left (est.)</div><div class="v num">${mmss(plan.total_time)}</div></div>
          <div class="stat"><div class="k">Driving left</div><div class="v num">${plan.total_distance.toFixed(1)}<small>m</small></div></div>
        </div>
        ${(plan.unplanned_object_ids || []).length ? `<div class="small" style="margin-top:8px"><b>Left out:</b> ${plan.unplanned_object_ids.map((id, i) => `${esc(id)} (${esc(plan.unplanned_reasons[i] || '')})`).join(', ')}</div>` : ''}
        <dl class="kv dev-only" style="margin-top:10px"><dt>plan_id</dt><dd>${plan.plan_id}</dd><dt>solver</dt><dd>${esc(plan.solver)} (${plan.solver === 'exact' ? 'optimal' : 'approximate'})</dd>
          <dt>capacity</dt><dd>${plan.capacity} object(s) per trip</dd><dt>planning took</dt><dd>${(plan.planning_time * 1000).toFixed(1)} ms</dd><dt>received</dt><dd>${ago(plan.t)}</dd></dl>`);
    } else setHTML(this.el.querySelector('#obPlan'), `<div class="nodata">Waiting for ${esc(this.app.cfg.topics.delivery_plan.name)}</div>`);

    const tm = store.deliveryTiming();
    setHTML(this.el.querySelector('#obTiming'), tm ? `<table>
      ${tm.times.map((t, i) => `<tr><td>Delivery ${i + 1}${i === 0 ? ' <span class="muted small">(incl. exploring)</span>' : ''}</td><td class="num">${mmss(t)}</td></tr>`).join('')}
      </table>
      ${Number.isFinite(tm.laterMean) ? `<div style="margin-top:8px">Later deliveries average <b>${mmss(tm.laterMean)}</b>: ${(tm.faster * 100).toFixed(0)}% faster than the first ${tm.faster >= 0.3 ? badge('good', 'meets target') : badge('warning', 'below 30% target')}</div>` : ''}`
      : '<div class="nodata">No deliveries yet.</div>');
  }
}
