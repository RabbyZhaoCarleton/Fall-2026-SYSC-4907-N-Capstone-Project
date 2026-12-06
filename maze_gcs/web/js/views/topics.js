// =============================================================================
// views/topics.js – Topics & logs tab (Developer mode only)
// Every topic the GUI uses with its rate, age, latency and last message, the
// ROS 2 node list, and /rosout with a level filter.
// =============================================================================

import { FRIENDLY } from '../config.js';
import { esc, setHTML, head, topicBadge, ago, clock } from './ui.js';

export class TopicsView {
  constructor(app) { this.app = app; this.sel = 'scan'; this.level = 'INFO'; this.filter = ''; }

  mount(el) {
    el.innerHTML = `${head('Topics &amp; logs', 'Every ROS 2 topic the GUI uses, the nodes running, and the ROS log.')}
      <div class="grid g2">
        <div class="card span2"><h2>Subscribed topics <span class="src">click a row to see its last message</span></h2><div class="table-wrap" id="tpTable"></div></div>
        <div class="card"><h2>Last message: <span class="mono" id="tpSelName"></span></h2><pre class="console" id="tpRaw" style="white-space:pre-wrap;margin:0"></pre></div>
        <div class="card"><h2>ROS 2 nodes</h2><div id="tpNodes"></div><div class="hr"></div><h2>Published by the GUI</h2><div id="tpPubs"></div></div>
        <div class="card span2"><h2>ROS log (/rosout)</h2>
          <div style="display:flex;gap:10px;align-items:center;margin-bottom:8px;flex-wrap:wrap">
            <div class="seg small" id="tpLv">${['DEBUG', 'INFO', 'WARN', 'ERROR'].map((l) => `<button data-l="${l}">${l}+</button>`).join('')}</div>
            <input id="tpFilter" placeholder="filter by node or text" style="background:var(--surface-2);border:1px solid var(--border);border-radius:6px;padding:5px 8px">
          </div>
          <div class="console" id="tpLog"></div></div>
      </div>`;
    this.el = el;
    el.querySelector('#tpTable').addEventListener('click', (e) => { const k = e.target.closest('tr')?.dataset.k; if (k) this.sel = k; });
    const lv = el.querySelector('#tpLv');
    const mark = () => lv.querySelectorAll('button').forEach((b) => b.classList.toggle('on', b.dataset.l === this.level));
    lv.addEventListener('click', (e) => { if (e.target.dataset.l) { this.level = e.target.dataset.l; mark(); } }); mark();
    el.querySelector('#tpFilter').addEventListener('input', (e) => { this.filter = e.target.value.toLowerCase(); });
  }

  render() {
    const { store, cfg } = this.app, s = store.s;
    const rows = Object.entries(cfg.topics).map(([k, t]) => {
      const st = s.topics[k];
      return `<tr data-k="${k}" style="cursor:pointer" class="${k === this.sel ? 'current' : ''}">
        <td>${esc(FRIENDLY[k] || k)}</td><td class="mono">${esc(t.name)}</td><td class="mono small">${esc(t.type)}</td>
        <td>${topicBadge(store, k)}</td><td class="num">${st ? st.hz.toFixed(1) : '–'}</td><td class="num">${st ? st.count : 0}</td>
        <td class="num">${st && Number.isFinite(st.latencyMs) ? st.latencyMs.toFixed(0) : '–'}</td><td class="small">${st ? ago(st.lastRx) : 'never'}</td></tr>`;
    }).join('');
    setHTML(this.el.querySelector('#tpTable'), `<table><tr><th>What</th><th>Topic</th><th>Type</th><th>Health</th><th class="num">Hz</th><th class="num">Msgs</th><th class="num">Latency ms</th><th>Last</th></tr>${rows}</table>`);

    const st = s.topics[this.sel];
    this.el.querySelector('#tpSelName').textContent = cfg.topics[this.sel]?.name || this.sel;
    setHTML(this.el.querySelector('#tpRaw'), esc(st ? JSON.stringify(st.last, null, 2) : 'nothing received'));

    const link = this.app.ros;
    const nodes = s.conn.source === 'live' ? link.nodes : ['(demo mode: simulated, no ROS graph)'];
    setHTML(this.el.querySelector('#tpNodes'), nodes.length ? `<div class="mono small" style="column-count:2">${nodes.map((n) => `<div>${esc(n)}</div>`).join('')}</div>` : '<div class="nodata">–</div>');
    setHTML(this.el.querySelector('#tpPubs'), `<table>${Object.values(cfg.commands).map((c) => `<tr><td class="mono small">${esc(c.name)}</td><td class="mono small muted">${esc(c.type)}</td></tr>`).join('')}</table>`);

    const order = ['DEBUG', 'INFO', 'WARN', 'ERROR', 'FATAL'], min = order.indexOf(this.level);
    const logs = s.logs.filter((l) => order.indexOf(l.level) >= min && (!this.filter || `${l.name} ${l.msg}`.toLowerCase().includes(this.filter))).slice(-300).reverse();
    setHTML(this.el.querySelector('#tpLog'), logs.length ? logs.map((l) => `<div class="row lv-${l.level}"><span>${clock(l.t)}</span><span>${l.level}</span><span>${esc(l.name)}</span><span>${esc(l.msg)}</span></div>`).join('') : '<div class="nodata">No log messages.</div>');
  }
}
