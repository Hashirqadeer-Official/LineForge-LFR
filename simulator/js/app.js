// LineForge LFR simulator: page, drawing and controls.
(function () {
  'use strict';
  const F = window.LFRFirmware, T = window.LFRTracks, W = window.LFRWorld, S = window.LFRSettings;
  const $ = id => document.getElementById(id);
  const STORE = 'lineforgeSim.v1';

  // ---------------------------------------------------------------- state
  let st = S.defaults();
  let trackId = 'sample';
  let showAdv = false;
  try {
    const saved = JSON.parse(localStorage.getItem(STORE) || 'null');
    if (saved && saved.st) {
      st = Object.assign(S.defaults(), saved.st);
      if (!Array.isArray(st.params) || st.params.length !== F.PARAM_COUNT + 1) st.params = S.defaults().params;
      st.steps = (st.steps || []).filter(x => x.a !== 5 && x.a !== 6);   // wait steps were removed
      trackId = saved.trackId || trackId;
      showAdv = !!saved.showAdv;
    }
  } catch (e) { /* no storage: defaults */ }

  function save() {
    try { localStorage.setItem(STORE, JSON.stringify({ st, trackId: trackId === 'image' ? 'sample' : trackId, showAdv })); }
    catch (e) { /* ignore */ }
  }

  function makeTrack(id) {
    const b = T.builtIn.find(t => t.id === id) || T.builtIn[0];
    return b.make();
  }

  let track = makeTrack(trackId);
  const world = new W.World(track, st.robot, F.Firmware);
  S.apply(world.fw, st);
  world.offTrackMm = 80;

  let paused = false, follow = false, simSpeed = 1;
  let placing = null;           // {phase:'pos'|'aim', x, y}
  let customStart = null;

  // ---------------------------------------------------------------- canvas
  const canvas = $('view');
  const ctx = canvas.getContext('2d');
  let view = { s: 0.2, ox: 0, oy: 0 };

  function resize() {
    const r = canvas.getBoundingClientRect();
    const dpr = window.devicePixelRatio || 1;
    canvas.width = Math.max(1, Math.round(r.width * dpr));
    canvas.height = Math.max(1, Math.round(r.height * dpr));
  }
  window.addEventListener('resize', resize);

  function computeView() {
    const cw = canvas.width, ch = canvas.height;
    if (follow) {
      const s = Math.min(cw, ch) / 900;
      view = { s, ox: cw / 2 - world.x * s, oy: ch / 2 - world.y * s };
    } else {
      const m = 30 * (window.devicePixelRatio || 1);
      const s = Math.min((cw - 2 * m) / track.width, (ch - 2 * m) / track.height);
      view = { s, ox: (cw - track.width * s) / 2, oy: (ch - track.height * s) / 2 };
    }
  }

  const ACT_COLOR = { 9: '#3ddc97', 1: '#ffb020', 2: '#ffb020', 3: '#ffb020', 4: '#ffb020',
    5: '#6aa8ff', 6: '#6aa8ff', 7: '#c77dff', 8: '#ffffff', 10: '#ffe14d', 0: '#666' };

  function draw() {
    computeView();
    ctx.setTransform(1, 0, 0, 1, 0, 0);
    ctx.fillStyle = '#08090b';
    ctx.fillRect(0, 0, canvas.width, canvas.height);
    ctx.setTransform(view.s, 0, 0, view.s, view.ox, view.oy);
    track.draw(ctx);
    // arena border
    ctx.strokeStyle = '#2a313b'; ctx.lineWidth = 2 / view.s;
    ctx.strokeRect(0, 0, track.width, track.height);
    // labels
    ctx.fillStyle = '#ffb020';
    ctx.font = (13 / view.s) + 'px system-ui';
    for (const l of track.labels || []) ctx.fillText(l.text, l.x, l.y);
    // start marker
    const sp = world.startPose;
    ctx.strokeStyle = '#3ddc97'; ctx.lineWidth = 3 / view.s;
    ctx.beginPath(); ctx.arc(sp.x, sp.y, 30, 0, Math.PI * 2); ctx.stroke();
    // trail
    const tr = world.trail;
    ctx.lineWidth = Math.max(4, 3 / view.s);
    for (let i = 1; i < tr.length; i++) {
      ctx.strokeStyle = ACT_COLOR[tr[i][2]] || '#3ddc97';
      ctx.globalAlpha = 0.25 + 0.6 * (i / tr.length);
      ctx.beginPath(); ctx.moveTo(tr[i - 1][0], tr[i - 1][1]); ctx.lineTo(tr[i][0], tr[i][1]); ctx.stroke();
    }
    ctx.globalAlpha = 1;
    drawRobot();
    if (placing && placing.phase === 'aim' && placing.mx !== undefined) {
      ctx.strokeStyle = '#ffb020'; ctx.lineWidth = 4 / view.s;
      ctx.beginPath(); ctx.moveTo(placing.x, placing.y); ctx.lineTo(placing.mx, placing.my); ctx.stroke();
    }
  }

  function drawRobot() {
    const c = world.cfg, fw = world.fw;
    ctx.save();
    ctx.translate(world.x, world.y);
    ctx.rotate(world.h);
    // chassis (x forward, y right)
    const back = -Math.max(40, c.length - c.sensorForward - 15);
    ctx.fillStyle = 'rgba(106,168,255,0.18)';
    ctx.strokeStyle = '#6aa8ff'; ctx.lineWidth = 2 / view.s;
    ctx.beginPath(); ctx.rect(back, -c.width / 2, c.sensorForward + 15 - back, c.width); ctx.fill(); ctx.stroke();
    // wheels
    ctx.fillStyle = '#c9ced6';
    for (const side of [-1, 1]) ctx.fillRect(-21, side * c.wheelBase / 2 - 8, 42, 16);
    // QTR sensors
    for (let s = 0; s < 8; s++) {
      const v = fw.lastProcessed[s] / 1000;
      ctx.fillStyle = fw.sensorOn(s) ? `rgb(${Math.round(40 + 215 * v)},${Math.round(60 + 160 * v)},60)` : '#ff5d5d';
      ctx.beginPath(); ctx.arc(c.sensorForward, (s - 3.5) * c.sensorPitch, 4.5, 0, Math.PI * 2); ctx.fill();
    }
    // side IR
    for (const [side, on] of [[-1, fw.irLeftActive], [1, fw.irRightActive]]) {
      ctx.fillStyle = on ? '#ff5d5d' : '#3ddc97';
      ctx.beginPath(); ctx.arc(c.irForward, side * c.irSide, 6, 0, Math.PI * 2); ctx.fill();
    }
    // heading arrow
    ctx.strokeStyle = '#ffffff'; ctx.lineWidth = 2 / view.s;
    ctx.beginPath(); ctx.moveTo(0, 0); ctx.lineTo(c.sensorForward - 12, 0); ctx.stroke();
    ctx.restore();
  }

  // ---------------------------------------------------------------- live panel
  const bars = $('bars');
  for (let s = 0; s < 8; s++) {
    const b = document.createElement('div'); b.className = 'bar'; b.innerHTML = '<i></i>'; bars.appendChild(b);
  }
  const counterNames = [['junctions', 'Junctions'], ['leftTurns', 'Left turns'], ['rightTurns', 'Right turns'],
    ['gaps', 'Gaps'], ['crosses', 'Cross'], ['tJunctions', 'T'], ['leftTs', 'Left T'], ['rightTs', 'Right T']];
  $('counters').innerHTML = counterNames.map(([k, n]) => `<div class="stat"><b id="c_${k}">0</b><span>${n}</span></div>`).join('');

  function updateLive() {
    const fw = world.fw;
    const act = fw.activityCode();
    $('liveAct').textContent = F.ACTIVITY[act];
    $('ovAct').textContent = F.ACTIVITY[act];
    $('ovTime').textContent = (world.runMs / 1000).toFixed(2) + ' s' + (paused ? '  (paused)' : '');
    bars.childNodes.forEach((b, s) => {
      b.firstChild.style.height = (fw.lastProcessed[s] / 10) + '%';
      b.className = 'bar' + (fw.sensorOn(s) ? '' : ' off');
    });
    $('livePos').textContent = 'Line position: ' + (fw.lastProcessedPos < 0 ? 'lost' : fw.lastProcessedPos)
      + ' (0 = S1, 3500 = centre, 7000 = S8)' + (fw.lineInverted ? ' • white line' : '');
    $('stIrL').textContent = fw.irLeftActive ? '●' : '○';
    $('stIrR').textContent = fw.irRightActive ? '●' : '○';
    $('stMot').textContent = fw.lastMotorLeft + ' / ' + fw.lastMotorRight;
    $('stSpd').textContent = Math.round((world.vL + world.vR) / 2);
    $('stLap').textContent = world.laps.length ? (world.laps[world.laps.length - 1] / 1000).toFixed(2) + ' s' : '—';
    $('stOff').textContent = world.offTrack;
    $('stRun').textContent = (world.runMs / 1000).toFixed(2) + ' s';
    $('stDist').textContent = (world.distance / 1000).toFixed(1) + ' m';
    for (const [k] of counterNames) $('c_' + k).textContent = fw.counters[k];
  }

  // ---------------------------------------------------------------- log
  const logEl = $('log');
  world.onLog = line => {
    if (/^[\d.]+ s {2}IR /.test(line)) return;
    logEl.textContent = line + '\n' + logEl.textContent.slice(0, 20000);
  };
  world.onFinished = why => { updateRunButtons(); };
  $('clearLog').onclick = () => { logEl.textContent = ''; };

  // ---------------------------------------------------------------- controls: header
  function updateRunButtons() {
    $('btnStart').disabled = world.fw.robotOn;
  }
  $('btnStart').onclick = () => {
    S.apply(world.fw, st);
    if (world.start()) world.log('START');
    updateRunButtons();
  };
  $('btnStop').onclick = () => { world.stop(); world.log('STOP'); updateRunButtons(); };
  $('btnReset').onclick = () => resetRobot();
  $('simSpeed').onchange = e => { simSpeed = +e.target.value; };
  $('btnPause').onclick = () => { paused = !paused; $('btnPause').classList.toggle('on', paused); };
  $('btnFollow').onclick = () => { follow = !follow; $('btnFollow').classList.toggle('on', follow); };
  $('btnPlace').onclick = () => {
    placing = { phase: 'pos' };
    $('placeHint').style.display = 'block';
  };
  window.addEventListener('keydown', e => {
    if (e.target.tagName === 'INPUT' || e.target.tagName === 'SELECT') return;
    if (e.code === 'Space') { e.preventDefault(); (world.fw.robotOn ? $('btnStop') : $('btnStart')).click(); }
    if (e.key === 'r' || e.key === 'R') resetRobot();
  });

  function resetRobot() {
    world.reset(customStart || track.start);
    S.apply(world.fw, st);
    logEl.textContent = '';
    updateRunButtons();
  }

  function toWorldXY(ev) {
    const r = canvas.getBoundingClientRect();
    const dpr = window.devicePixelRatio || 1;
    const px = (ev.clientX - r.left) * dpr, py = (ev.clientY - r.top) * dpr;
    return [(px - view.ox) / view.s, (py - view.oy) / view.s];
  }
  canvas.addEventListener('pointerdown', ev => {
    if (!placing) return;
    const [x, y] = toWorldXY(ev);
    placing = { phase: 'aim', x, y };
  });
  canvas.addEventListener('pointermove', ev => {
    if (!placing || placing.phase !== 'aim') return;
    const [x, y] = toWorldXY(ev);
    placing.mx = x; placing.my = y;
  });
  canvas.addEventListener('pointerup', ev => {
    if (!placing || placing.phase !== 'aim') return;
    const [x, y] = toWorldXY(ev);
    const dx = x - placing.x, dy = y - placing.y;
    const h = Math.hypot(dx, dy) > 20 ? Math.atan2(dy, dx) : 0;
    customStart = { x: placing.x, y: placing.y, h };
    placing = null;
    $('placeHint').style.display = 'none';
    resetRobot();
  });

  // ---------------------------------------------------------------- tabs
  document.querySelectorAll('.tabs button').forEach(b => {
    b.onclick = () => {
      document.querySelectorAll('.tabs button').forEach(x => x.classList.toggle('active', x === b));
      document.querySelectorAll('.pane').forEach(p => p.classList.toggle('active', p.id === 'pane-' + b.dataset.tab));
    };
  });

  // ---------------------------------------------------------------- settings UI
  function changed() { S.apply(world.fw, st); save(); }

  function el(html) { const d = document.createElement('div'); d.innerHTML = html.trim(); return d.firstChild; }

  // PID: value 0..255 and divider like the app.
  const DIVS = ['÷1', '÷10', '÷100', '÷1k', '÷10k'];
  for (const [key, name] of [['kp', 'Kp'], ['ki', 'Ki'], ['kd', 'Kd']]) {
    const row = el(`<div class="row"><label>${name} <span class="unit" id="g_${key}"></span></label>
      <input type="number" min="0" max="255" id="v_${key}">
      <select id="d_${key}">${DIVS.map((d, i) => `<option value="${i}">${d}</option>`).join('')}</select></div>`);
    $('pidRows').appendChild(row);
    const upd = () => { $('g_' + key).textContent = '= ' + (st[key].v / Math.pow(10, st[key].d)); };
    $('v_' + key).value = st[key].v; $('d_' + key).value = st[key].d; upd();
    $('v_' + key).onchange = e => { st[key].v = clampInt(e.target.value, 0, 255); e.target.value = st[key].v; upd(); changed(); };
    $('d_' + key).onchange = e => { st[key].d = +e.target.value; upd(); changed(); };
  }

  function clampInt(v, lo, hi) { v = Math.round(+v); if (!isFinite(v)) v = lo; return Math.min(hi, Math.max(lo, v)); }

  $('base').value = st.base; $('max').value = st.max;
  $('base').onchange = e => { st.base = clampInt(e.target.value, 0, 100); if (st.base > st.max) st.max = st.base; $('max').value = st.max; e.target.value = st.base; changed(); };
  $('max').onchange = e => { st.max = clampInt(e.target.value, 0, 100); if (st.max < st.base) st.base = st.max; $('base').value = st.base; e.target.value = st.max; changed(); };
  $('sharpTurn').value = st.sharpTurn ? '1' : '0';
  $('sharpTurn').onchange = e => { st.sharpTurn = e.target.value === '1'; changed(); };
  $('pivotSpeed').value = st.pivotSpeed;
  $('pivotSpeed').onchange = e => { st.pivotSpeed = clampInt(e.target.value, 10, 100); e.target.value = st.pivotSpeed; changed(); };
  $('routeOn').value = st.route ? '1' : '0';
  $('routeOn').onchange = e => { st.route = e.target.value === '1'; changed(); };
  $('turnDelay').value = st.turnDelay;
  $('turnDelay').onchange = e => { st.turnDelay = clampInt(e.target.value, 0, 500); e.target.value = st.turnDelay; changed(); };

  // Rule settings (ids 1..41), scaled like the app.
  const groupTarget = {
    'Speed': 'paramsSpeed', 'PID': 'paramsPID', 'Line sensors': 'paramsRules', 'Sharp turn': 'paramsRules',
    'When the line ends': 'paramsRules', 'IR count rule': 'paramsRules', 'At junctions': 'paramsRoute', 'Route': 'paramsRoute',
  };
  const advRows = [];
  const lastGroupIn = {};
  for (const p of S.PARAM_UI) {
    const target = $(groupTarget[p.group]);
    if (lastGroupIn[target.id] !== p.group) {
      const h = el(`<h3>${p.group}</h3>`);
      target.appendChild(h);
      lastGroupIn[target.id] = p.group;
    }
    const [lo, hi] = F.PARAM_DEFS[p.id];
    const scale = S.PARAM_SCALE[p.id];
    let row;
    if (Array.isArray(p.kind)) {
      row = el(`<div class="row"><label>${p.label}</label><select>${p.kind.map((k, i) => `<option value="${i + (p.base || 0)}">${k}</option>`).join('')}</select></div>`);
      const sel = row.querySelector('select');
      sel.value = st.params[p.id];
      sel.onchange = () => { st.params[p.id] = +sel.value; changed(); };
    } else {
      row = el(`<div class="row"><label>${p.label}</label><input type="number" min="${lo * scale}" max="${hi * scale}" step="${scale}"><span class="unit">${p.unit || ''}</span></div>`);
      const inp = row.querySelector('input');
      inp.value = st.params[p.id] * scale;
      inp.onchange = () => {
        st.params[p.id] = clampInt(Math.round(+inp.value / scale), lo, hi);
        inp.value = st.params[p.id] * scale;
        changed();
      };
    }
    if (p.adv) advRows.push(row);
    target.appendChild(row);
  }
  function applyAdv() { advRows.forEach(r => { r.style.display = showAdv ? '' : 'none'; }); }
  $('showAdv').checked = showAdv;
  $('showAdv').onchange = e => { showAdv = e.target.checked; applyAdv(); save(); };
  applyAdv();

  // Route steps
  $('newAct').innerHTML = S.ROUTE_ACTIONS.map(r => `<option value="${r.a}">${r.label}</option>`).join('');
  function renderSteps() {
    const ul = $('steps');
    ul.innerHTML = '';
    st.steps.forEach((s, i) => {
      const def = S.ROUTE_ACTIONS.find(r => r.a === s.a) || { label: '?' };
      const li = el(`<li><span class="n">${i + 1}.</span><span style="flex:1">${def.label}</span>
        <button data-up>↑</button><button data-del>✕</button></li>`);
      li.querySelector('[data-del]').onclick = () => { st.steps.splice(i, 1); renderSteps(); changed(); };
      li.querySelector('[data-up]').onclick = () => {
        if (i > 0) { [st.steps[i - 1], st.steps[i]] = [st.steps[i], st.steps[i - 1]]; renderSteps(); changed(); }
      };
      ul.appendChild(li);
    });
    if (!st.steps.length) ul.innerHTML = '<li class="help">No steps.</li>';
  }
  $('addStep').onclick = () => {
    if (st.steps.length >= 32) return;
    st.steps.push({ a: +$('newAct').value, s: 0 });
    renderSteps(); changed();
  };
  renderSteps();

  // Robot body
  const ROBOT_FIELDS = [
    ['wheelBase', 'Wheel distance (centre to centre)', 'mm'],
    ['sensorForward', 'QTR row in front of the axle', 'mm'],
    ['sensorPitch', 'QTR sensor spacing', 'mm'],
    ['irForward', 'Side IR in front of the axle', 'mm'],
    ['irSide', 'Side IR from the centre line', 'mm'],
    ['topSpeed', 'Wheel speed at 100 % PWM', 'mm/s'],
    ['motorLag', 'Motor response time', 'ms'],
    ['deadband', 'Motor dead band (does not turn below)', '% PWM'],
    ['leftStrength', 'Left motor strength', '%'],
    ['rightStrength', 'Right motor strength', '%'],
    ['noise', 'Sensor noise', '%'],
    ['length', 'Chassis length (drawing)', 'mm'],
    ['width', 'Chassis width (drawing)', 'mm'],
  ];
  function renderRobot() {
    const box = $('robotRows');
    box.innerHTML = '';
    for (const [k, label, unit] of ROBOT_FIELDS) {
      const row = el(`<div class="row"><label>${label}</label><input type="number" step="any"><span class="unit">${unit}</span></div>`);
      const inp = row.querySelector('input');
      inp.value = world.cfg[k];
      inp.onchange = () => {
        const v = +inp.value;
        if (!isFinite(v) || v < 0) { inp.value = world.cfg[k]; return; }
        world.cfg[k] = v; st.robot[k] = v; save();
      };
      box.appendChild(row);
    }
  }
  $('robotDefaults').onclick = () => {
    st.robot = {};
    Object.assign(world.cfg, W.DEFAULT_ROBOT);
    renderRobot(); save();
  };
  renderRobot();

  // Tracks
  $('trackSel').innerHTML = T.builtIn.map(b => `<option value="${b.id}">${b.make().name}</option>`).join('');
  $('trackSel').value = trackId;
  function setTrack(t, id) {
    track = t; trackId = id; customStart = null;
    world.setTrack(t);
    S.apply(world.fw, st);
    $('trackNote').textContent = t.note || '';
    logEl.textContent = '';
    updateRunButtons();
    save();
  }
  $('trackSel').onchange = e => setTrack(makeTrack(e.target.value), e.target.value);
  $('trackNote').textContent = track.note || '';
  $('offMm').onchange = e => { world.offTrackMm = clampInt(e.target.value, 20, 300); e.target.value = world.offTrackMm; };

  $('imgFile').onchange = e => {
    const file = e.target.files && e.target.files[0];
    if (!file) return;
    const reader = new FileReader();
    reader.onload = () => {
      const img = new Image();
      img.onload = () => {
        const widthMm = clampInt($('imgWidth').value, 300, 20000);
        const w = Math.round(widthMm / 2), h = Math.max(1, Math.round(img.height * w / img.width));
        const c = document.createElement('canvas'); c.width = w; c.height = h;
        const cx = c.getContext('2d');
        cx.drawImage(img, 0, 0, w, h);
        const data = cx.getImageData(0, 0, w, h).data;
        const t = T.buildImageTrack(file.name, data, w, h, {
          mmPerPx: 2, lineIs: $('imgLine').value, cleanMm: +$('imgClean').value || 0, output: $('imgOut').value,
        });
        const opt = document.createElement('option');
        opt.value = 'image'; opt.textContent = 'Picture: ' + file.name;
        [...$('trackSel').options].filter(o => o.value === 'image').forEach(o => o.remove());
        $('trackSel').appendChild(opt); $('trackSel').value = 'image';
        setTrack(t, 'image');
        $('btnPlace').click();
      };
      img.src = reader.result;
    };
    reader.readAsDataURL(file);
  };

  // ---------------------------------------------------------------- main loop
  let lastT = performance.now(), carry = 0, liveTick = 0;
  function frame(t) {
    const realMs = Math.min(100, t - lastT);
    lastT = t;
    if (!paused) {
      carry += realMs * simSpeed;
      let n = Math.floor(carry);
      carry -= n;
      n = Math.min(n, 1000);
      for (let i = 0; i < n; i++) world.step();
    }
    draw();
    if (++liveTick % 3 === 0) { updateLive(); updateRunButtons(); }
    requestAnimationFrame(frame);
  }
  resize();
  updateRunButtons();
  requestAnimationFrame(frame);
  // index.html?autostart = press Start as soon as the page opens.
  if (/[?&]autostart\b/.test(location.search)) $('btnStart').click();
})();
