// =============================================================================
// views/map_page.js – Maze map tab: big map, layer switches, map facts
// =============================================================================

import { MapView, LAYERS, exitColor } from './map_view.js';
import { esc, setHTML, head, src, ago, badge } from './ui.js';

export class MapPage {
  constructor(app) { this.app = app; }

  mount(el) {
    const cfg = this.app.cfg;
    el.innerHTML = `${head('Maze map', 'What the robot has discovered so far (FR-3). Drag to pan, scroll to zoom, hover for details.')}
      <div class="grid g-main">
        <div class="card"><h2>Explored maze ${src(cfg, 'map', 'tf', 'delivery_plan')}</h2>
          <div id="mpMap" style="height:600px"></div>
          <div class="layers" id="mpLayers">${LAYERS.map((l) => `
            <label><input type="checkbox" data-l="${l.key}" ${l.on ? 'checked' : ''}><i class="swatch" style="background:var(${l.sw})"></i>${l.label}</label>`).join('')}</div>
        </div>
        <div class="grid" style="align-content:start">
          <div class="card"><h2>Robot</h2><div id="mpRobot"></div></div>
          <div class="card"><h2>Exits</h2>
            <p class="explain simple-only">Exits are openings in the outer wall. Each one has a bin for one class of object.</p>
            <div id="mpExits"></div></div>
          <div class="card"><h2>Map</h2>
            <p class="explain simple-only">The LiDAR fills the map in as the robot drives: white = wall, grey = floor it has seen, dark = not seen yet. Purple “frontiers” are the edges still to explore.</p>
            <div id="mpInfo"></div></div>
          <div class="card dev-only"><h2>TF frames ${src(cfg, 'tf', 'tf_static')}</h2><div id="mpTf"></div></div>
        </div>
      </div>`;
    const box = el.querySelector('#mpMap');
    this.map = new MapView(box, this.app.store);
    box.style.height = '600px';
    el.querySelector('#mpLayers').addEventListener('change', (e) => { this.map.layers[e.target.dataset.l] = e.target.checked; });
    this.el = el;
  }

  render() {
    const { store, cfg } = this.app, s = store.s, dev = this.app.dev();
    this.map.draw();
    const p = s.pose;
    setHTML(this.el.querySelector('#mpRobot'), p ? `<div class="stats">
        <div class="stat"><div class="k">Position x</div><div class="v num">${p.x.toFixed(2)}<small>m</small></div></div>
        <div class="stat"><div class="k">Position y</div><div class="v num">${p.y.toFixed(2)}<small>m</small></div></div>
        <div class="stat"><div class="k">Heading</div><div class="v num">${(p.yaw * 180 / Math.PI).toFixed(0)}<small>°</small></div></div>
        <div class="stat"><div class="k">Distance driven</div><div class="v num">${trailLen(s.trail).toFixed(1)}<small>m</small></div></div>
      </div><div class="small muted" style="margin-top:8px">Start = (0, 0), facing +x. Source: ${esc(p.source)} · ${ago(p.t)}</div>`
      : '<div class="nodata">No robot position yet (needs TF map→base_link or /odom).</div>');

    const exits = store.knownExits();
    const n = cfg.mission.expected_exits;
    const objs = s.objects;
    setHTML(this.el.querySelector('#mpExits'), (exits.length ? `<table><tr><th>Exit</th><th class="num">x, y (m)</th><th class="num">Objects for it</th></tr>${exits.map((e) => {
      const mine = objs.filter((o) => o.exit_id === e.id);
      return `<tr><td><span class="chip"><i class="swatch" style="background:var(${exitColor(store, e.id)})"></i>${esc(e.id)}</span></td>
        <td class="num">${e.x.toFixed(2)}, ${e.y.toFixed(2)}</td><td class="num">${mine.filter((o) => o.state === 2).length}/${mine.length} delivered</td></tr>`;
    }).join('')}</table>` : '<div class="nodata">No exits found yet.</div>') +
      `<div style="margin-top:8px">${exits.length >= n ? badge('good', `${exits.length} of ${n} exits found`) : badge('none', `${exits.length} of ${n} exits found`)}</div>`);

    const g = s.map;
    if (g) {
      const a = g.res * g.res;
      setHTML(this.el.querySelector('#mpInfo'), `<div class="stats">
        <div class="stat"><div class="k">Floor explored</div><div class="v num">${(g.counts.free * a).toFixed(1)}<small>m²</small></div></div>
        <div class="stat"><div class="k">Open frontiers</div><div class="v num">${s.frontiers.filter((f) => f.state !== 2).length}</div></div>
      </div>
      <dl class="kv" style="margin-top:10px">
        <dt>Size</dt><dd>${(g.w * g.res).toFixed(2)} × ${(g.h * g.res).toFixed(2)} m (${g.w} × ${g.h} cells)</dd>
        <dt>Resolution</dt><dd>${(g.res * 100).toFixed(0)} cm per cell</dd>
        <dt>Updated</dt><dd>${ago(g.t)}</dd>
        ${dev ? `<dt>Origin</dt><dd>(${g.ox.toFixed(3)}, ${g.oy.toFixed(3)}) yaw ${(g.oyaw * 180 / Math.PI).toFixed(1)}°</dd>
        <dt>Cells</dt><dd>free ${g.counts.free} · wall ${g.counts.occ} · unknown ${g.counts.unk}</dd>
        <dt>Costmap</dt><dd>${s.costmap ? `${s.costmap.w}×${s.costmap.h}, ${ago(s.costmap.t)}` : 'none'}</dd>` : ''}
      </dl>`);
    } else setHTML(this.el.querySelector('#mpInfo'), `<div class="nodata">Waiting for ${esc(cfg.topics.map.name)}</div>`);

    if (dev) {
      const rows = [...s.tf.entries()].sort().map(([child, t]) => `<tr><td class="mono">${esc(t.parent)} → ${esc(child)}</td><td class="num">${t.x.toFixed(2)}, ${t.y.toFixed(2)}, ${(t.yaw * 180 / Math.PI).toFixed(0)}°</td><td class="small muted">${t.static ? 'static' : ago(t.t)}</td></tr>`);
      setHTML(this.el.querySelector('#mpTf'), rows.length ? `<table>${rows.join('')}</table>` : '<div class="nodata">No TF yet</div>');
    }
  }
}

function trailLen(tr) { let d = 0; for (let i = 1; i < tr.length; i++) d += Math.hypot(tr[i][0] - tr[i - 1][0], tr[i][1] - tr[i - 1][1]); return d; }
