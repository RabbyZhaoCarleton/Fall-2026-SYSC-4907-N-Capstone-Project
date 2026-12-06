// =============================================================================
// views/controls.js – start / stop / resume / manual drive (FR-11)
//
// The E-STOP button lives in the top bar (always visible). This panel holds
// the mission buttons and the manual-drive joystick. Everything goes through
// app.backend(), which is either RosLink (real robot) or DemoSim.
//
// Manual drive ("override"): enable the switch, then drag the joystick or use
// the keyboard (W/S forward/back, A/D turn, Q/E slide sideways, mecanum).
// The command is sent `teleop.rate_hz` times a second while it is enabled;
// letting go sends zero. With safety_mux.launch.py, twist_mux gives this
// command priority over Nav2.
// =============================================================================

/** True when a key press is meant for a text box (not a checkbox or slider). */
export const isTyping = (t) => t.tagName === 'TEXTAREA' || (t.tagName === 'INPUT' && !['checkbox', 'range', 'radio', 'button'].includes(t.type));

export class Controls {
  constructor(app) {
    this.app = app;
    this.keys = new Set();
    this.pad = { x: 0, y: 0, active: false };
    this.strafe = false;
    this.scale = 0.6;
    setInterval(() => this._sendTeleop(), 1000 / (app.cfg.teleop.rate_hz || 10));
    window.addEventListener('keydown', (e) => {
      if (isTyping(e.target)) return;
      const k = e.key.toLowerCase();
      if ('wasdqe'.includes(k) && k.length === 1) { this.keys.add(k); if (this.app.store.s.control.override) e.preventDefault(); }
    });
    window.addEventListener('keyup', (e) => this.keys.delete(e.key.toLowerCase()));
    window.addEventListener('blur', () => this.keys.clear());
  }

  mount(el) {
    el.innerHTML = `
      <div class="controls">
        <button class="btn go big" data-c="start" title="Start the mission (resumes exploration, calls the start service)">▶ Start mission</button>
        <button class="btn warn big" data-c="stop" title="Controlled stop: hold position, pause exploration">❚❚ Stop / hold</button>
        <button class="btn" data-c="resume" title="Release the hold and continue">↻ Resume</button>
        <button class="btn" data-c="estop2" title="Same as the red button at the top (Space)">■ E-stop</button>
      </div>
      <div class="hr"></div>
      <label class="switch"><input type="checkbox" id="ovr"> Manual drive (override autonomy)</label>
      <div class="drive">
        <div class="pad disabled" id="pad">
          <span class="lbl" style="left:76px;top:6px">FWD</span>
          <span class="lbl" style="left:74px;bottom:6px">BACK</span>
          <span class="lbl" style="left:8px;top:78px" id="padL">LEFT</span>
          <span class="lbl" style="right:8px;top:78px" id="padR">RIGHT</span>
          <div class="knob"></div>
        </div>
        <div>
          <label class="switch small" title="Mecanum: left/right on the joystick slides sideways instead of turning">
            <input type="checkbox" id="strafe"> Sideways (strafe) instead of turn</label>
          <div style="margin-top:10px" class="small muted">Speed limit</div>
          <input type="range" id="spd" min="0.1" max="1" step="0.05" value="0.6" style="width:100%">
          <div class="small num" id="spdTxt"></div>
          <div class="small num" id="teleTxt" style="margin-top:8px"></div>
          <div class="small muted" style="margin-top:8px">Keys: W/S, A/D turn, Q/E sideways</div>
        </div>
      </div>
      <div class="small muted" id="ctlMsg" style="margin-top:8px"></div>`;
    el.addEventListener('click', async (e) => {
      const c = e.target.closest('[data-c]')?.dataset.c; if (!c) return;
      const b = this.app.backend();
      if (c === 'estop2') { this.app.toggleEstop(); return; }
      const res = await b[c]();
      if (res) { this.msg(res.text); this.app.toast(res.ok ? 'good' : 'warning', res.text); }
    });
    this.ovr = el.querySelector('#ovr');
    this.ovr.addEventListener('change', () => {
      this.app.backend().setOverride(this.ovr.checked);
      this.padEl.classList.toggle('disabled', !this.ovr.checked);
      this.msg(this.ovr.checked ? 'Manual drive ON: autonomy paused while you drive.' : 'Manual drive OFF: autonomy resumes.');
    });
    el.querySelector('#strafe').addEventListener('change', (e) => {
      this.strafe = e.target.checked;
      el.querySelector('#padL').textContent = this.strafe ? 'SLIDE L' : 'LEFT';
      el.querySelector('#padR').textContent = this.strafe ? 'SLIDE R' : 'RIGHT';
    });
    const spd = el.querySelector('#spd');
    spd.addEventListener('input', () => { this.scale = +spd.value; });
    this.spdTxt = el.querySelector('#spdTxt'); this.teleTxt = el.querySelector('#teleTxt'); this.msgEl = el.querySelector('#ctlMsg');

    // joystick
    this.padEl = el.querySelector('#pad'); const knob = this.padEl.querySelector('.knob');
    const R = 58;
    const move = (e) => {
      if (!this.pad.active) return;
      const r = this.padEl.getBoundingClientRect();
      let x = (e.clientX - r.left - r.width / 2) / R, y = -(e.clientY - r.top - r.height / 2) / R;
      const m = Math.hypot(x, y); if (m > 1) { x /= m; y /= m; }
      this.pad.x = x; this.pad.y = y;
      knob.style.left = `${58 + x * R}px`; knob.style.top = `${58 - y * R}px`;
    };
    const end = () => { this.pad = { x: 0, y: 0, active: false }; knob.style.left = '58px'; knob.style.top = '58px'; };
    this.padEl.addEventListener('pointerdown', (e) => {
      if (!this.app.store.s.control.override) { this.msg('Turn on "Manual drive" first.'); return; }
      this.pad.active = true; this.padEl.setPointerCapture(e.pointerId); move(e);
    });
    this.padEl.addEventListener('pointermove', move);
    this.padEl.addEventListener('pointerup', end);
    this.padEl.addEventListener('pointercancel', end);
  }
  msg(t) { if (this.msgEl) this.msgEl.textContent = t; }

  /** Joystick / keys -> body velocity, sent at teleop.rate_hz. */
  _sendTeleop() {
    const s = this.app.store.s, T = this.app.cfg.teleop;
    if (this.ovr && this.ovr.checked !== s.control.override) this.ovr.checked = s.control.override;
    if (!s.control.override) return;
    let fwd = this.pad.y, side = this.pad.x;
    const k = this.keys;
    if (k.has('w')) fwd = 1; if (k.has('s')) fwd = -1;
    let turn = 0, slide = 0;
    if (this.strafe) slide = -side; else turn = -side;
    if (k.has('a')) turn = 1; if (k.has('d')) turn = -1;
    if (k.has('q')) slide = 1; if (k.has('e')) slide = -1;
    const vx = fwd * T.max_linear * this.scale, vy = slide * T.max_linear * this.scale, wz = turn * T.max_angular * this.scale;
    this.app.backend().teleop(vx, vy, wz);
    if (this.teleTxt) this.teleTxt.textContent = `Sending vx ${vx.toFixed(2)} m/s · vy ${vy.toFixed(2)} m/s · ω ${wz.toFixed(2)} rad/s`;
    if (this.spdTxt) this.spdTxt.textContent = `max ${(T.max_linear * this.scale).toFixed(2)} m/s, ${(T.max_angular * this.scale).toFixed(2)} rad/s`;
  }
  render() {
    const T = this.app.cfg.teleop;
    if (this.spdTxt && !this.app.store.s.control.override) {
      this.spdTxt.textContent = `max ${(T.max_linear * this.scale).toFixed(2)} m/s, ${(T.max_angular * this.scale).toFixed(2)} rad/s`;
      this.teleTxt.textContent = '';
    }
  }
}
