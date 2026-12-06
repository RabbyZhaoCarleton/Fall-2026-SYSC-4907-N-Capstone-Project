// =============================================================================
// views/camera.js – Camera tab (Pi Camera 3 on the gripper + GCS classifier)
// Live JPEG frames from /camera/image_raw/compressed with the classifier's
// result drawn on top (contour, box, class label), proposal 2.3.3 / FR-10.
// =============================================================================

import { css, fitCanvas } from '../widgets/charts.js';
import { exitColor } from './map_view.js';
import { esc, setHTML, head, src, badge, ago } from './ui.js';
import { now } from '../store.js';

export class CameraView {
  constructor(app) { this.app = app; this.overlay = true; }

  mount(el) {
    const cfg = this.app.cfg;
    el.innerHTML = `${head('Camera', 'Live view from the gripper camera, with what the object classifier detected.')}
      <div class="grid g-main">
        <div class="card"><h2>Live feed ${src(cfg, 'camera', 'classification')}</h2>
          <div class="cam-box" id="caBox"><img id="caImg" alt="camera frame"><canvas id="caOv"></canvas>
            <div class="cam-empty" id="caEmpty">No camera frames yet.<br>Waiting for ${esc(cfg.topics.camera.name)}</div></div>
          <label class="switch small" style="margin-top:10px"><input type="checkbox" id="caOvOn" checked> Show detection overlay</label>
        </div>
        <div class="grid" style="align-content:start">
          <div class="card"><h2>Classification</h2>
            <p class="explain simple-only">The ground station finds the object by colour, then its shape and size. A result is accepted after 5 matching frames in a row (proposal 2.3.3).</p>
            <div id="caCls"></div></div>
          <div class="card"><h2>Stream</h2><div id="caStream"></div></div>
        </div>
      </div>`;
    this.el = el;
    this.img = el.querySelector('#caImg'); this.ov = el.querySelector('#caOv');
    el.querySelector('#caOvOn').addEventListener('change', (e) => { this.overlay = e.target.checked; });
  }

  render() {
    const { store, cfg } = this.app, s = store.s, cam = s.camera, c = s.classification, dev = this.app.dev();
    const fresh = cam && now() - cam.t < 3;
    this.el.querySelector('#caEmpty').hidden = !!cam;
    if (cam && this.img.src !== cam.url) this.img.src = cam.url;
    this.img.style.opacity = fresh ? 1 : 0.4;

    // overlay: scale classifier pixel coords to the displayed image (object-fit: contain)
    const { ctx, w, h } = fitCanvas(this.ov);
    ctx.clearRect(0, 0, w, h);
    const cFresh = c && now() - c.t < 1.5;
    if (this.overlay && cFresh && c.bbox && this.img.naturalWidth) {
      const iw = c.image_width || this.img.naturalWidth, ih = c.image_height || this.img.naturalHeight;
      const k = Math.min(w / iw, h / ih), ox = (w - iw * k) / 2, oy = (h - ih * k) / 2;
      const col = css(exitColor(store, c.exit_id));
      ctx.strokeStyle = col; ctx.lineWidth = 3;
      if (c.contour && c.contour.length > 2) {
        ctx.beginPath(); c.contour.forEach(([x, y], i) => (i ? ctx.lineTo(ox + x * k, oy + y * k) : ctx.moveTo(ox + x * k, oy + y * k))); ctx.closePath(); ctx.stroke();
      }
      const [bx, by, bw] = c.bbox;
      ctx.setLineDash([6, 4]); ctx.lineWidth = 1.5; ctx.strokeRect(ox + bx * k, oy + by * k, bw * k, c.bbox[3] * k); ctx.setLineDash([]);
      const label = `${c.object_class}${c.exit_id ? ` → ${c.exit_id}` : ''}${Number.isFinite(c.confidence) ? `  ${(c.confidence * 100).toFixed(0)}%` : ''}`;
      ctx.font = '600 14px system-ui'; const tw = ctx.measureText(label).width;
      const lx = ox + bx * k, ly = Math.max(22, oy + by * k - 6);
      ctx.fillStyle = col; ctx.fillRect(lx, ly - 18, tw + 12, 22);
      ctx.fillStyle = '#fff'; ctx.fillText(label, lx + 6, ly - 2);
    }

    setHTML(this.el.querySelector('#caCls'), c ? `
      <div class="doing" style="font-size:18px">${esc(c.object_class || '?')} ${c.exit_id ? `→ <span class="chip"><i class="swatch" style="background:var(${exitColor(store, c.exit_id)})"></i>${esc(c.exit_id)}</span>` : ''}</div>
      <div class="stats">
        ${c.color ? `<div class="stat"><div class="k">Colour</div><div class="v" style="font-size:18px">${esc(c.color)}</div></div>` : ''}
        ${c.shape ? `<div class="stat"><div class="k">Shape</div><div class="v" style="font-size:18px">${esc(c.shape)}</div></div>` : ''}
        ${Number.isFinite(c.size_cm) ? `<div class="stat"><div class="k">Size</div><div class="v num">${c.size_cm.toFixed(1)}<small>cm</small></div></div>` : ''}
        ${Number.isFinite(c.confidence) ? `<div class="stat"><div class="k">Confidence</div><div class="v num">${(c.confidence * 100).toFixed(0)}<small>%</small></div></div>` : ''}
        ${Number.isFinite(c.consistent_frames) ? `<div class="stat"><div class="k">Matching frames</div><div class="v num">${c.consistent_frames}<small>/ 5</small></div>
          <div class="sub">${c.consistent_frames >= 5 ? badge('good', 'accepted') : badge('none', 'confirming')}</div></div>` : ''}
      </div>
      <div class="small muted" style="margin-top:8px">${cFresh ? 'Object in view now' : `Last detection ${ago(c.t)}`}${c.object_id && dev ? ` · ${esc(c.object_id)}` : ''}</div>`
      : `<div class="nodata">No classification yet (${esc(cfg.topics.classification.name)}).</div>`);

    const st = s.topics.camera;
    setHTML(this.el.querySelector('#caStream'), cam ? `<dl class="kv">
      <dt>Frame rate</dt><dd>${cam.fps.toFixed(1)} fps (target 10 fps, proposal 2.3.4)</dd>
      <dt>Last frame</dt><dd>${ago(cam.t)}</dd>
      ${dev ? `<dt>Format</dt><dd>${esc(cam.format)}</dd><dt>Frames</dt><dd>${cam.frames}</dd>
      <dt>Resolution</dt><dd>${this.img.naturalWidth} × ${this.img.naturalHeight}</dd>
      <dt>Latency</dt><dd>${st && Number.isFinite(st.latencyMs) ? st.latencyMs.toFixed(0) + ' ms' : '–'}</dd>
      <dt>GUI throttle</dt><dd>${cfg.topics.camera.throttle_ms} ms</dd>` : ''}</dl>`
      : '<div class="nodata">No stream.</div>');
  }
}
