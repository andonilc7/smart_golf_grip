/*
 * Swing player for swing_dashboard.py.
 * All per-frame playback (golfer, heat map, gauge, scrubber, playhead) runs here in the
 * browser; the server only sends one swing payload when a swing is selected.
 * Dash loads every file in assets/ automatically.
 */
(function () {
  'use strict';

  const C = {
    panel: '#16191e', text: '#eceff3', text2: '#9aa3ad', grid: '#2a2f36', line: '#3a4049',
    accent: '#338ced', lead: '#e76624', trail: '#00a888',
    good: '#0aac23', warn: '#fbb315', crit: '#dc3c3d',
  };
  // Sequential single-hue ramp for a dark surface: near-zero stays visible (lifted off
  // the panel colour), lightness rises monotonically with pressure.
  const RAMP = [[0, '#1f2937'], [0.12, '#173a66'], [0.3, '#1b64be'], [0.5, '#338ced'],
                [0.7, '#6aabf1'], [0.86, '#b6d5f8'], [1, '#f3f8ff']].map(([s, h]) => [s, hexRgb(h)]);
  const SPEEDS = [0.25, 0.5, 1, 2];
  const SVGNS = 'http://www.w3.org/2000/svg';

  const S = {
    ui: null, d: null, t: 0, playing: false, speed: 1, live: false, liveData: null,
    sens: 100, smooth: 'off', numbers: false, rowT: null, frames: null, lastTs: null,
    wasPlaying: false, dirty: true, pending: undefined, liveTimer: null, lastInteract: 0,
  };
  const E = {};   // DOM handles

  // ------------------------------------------------------------------ utilities
  function hexRgb(h) { const n = parseInt(h.slice(1), 16); return [(n >> 16) & 255, (n >> 8) & 255, n & 255]; }
  const LUT = [];
  function rampColor(f) {
    f = Math.max(0, Math.min(1, f));
    if (LUT.length) return LUT[Math.round(f * 255)];
    return rampExact(f);
  }
  function rampExact(f) {
    for (let i = 1; i < RAMP.length; i++) {
      if (f <= RAMP[i][0]) {
        const [s0, c0] = RAMP[i - 1], [s1, c1] = RAMP[i];
        const u = (f - s0) / (s1 - s0);
        return `rgb(${c0.map((v, j) => Math.round(v + (c1[j] - v) * u)).join(',')})`;
      }
    }
    return 'rgb(243,248,255)';
  }
  function lum(f) { return f > 0.62; }   // light cell -> dark label
  function bsearch(arr, t) {           // largest k with arr[k] <= t (or -1)
    let lo = 0, hi = arr.length - 1, k = -1;
    while (lo <= hi) { const m = (lo + hi) >> 1; if (arr[m] <= t) { k = m; lo = m + 1; } else hi = m - 1; }
    return k;
  }
  function interp(xs, ys, t) {
    const n = xs.length;
    if (!n) return null;
    const k = bsearch(xs, t);
    if (k < 0) return ys[0];
    if (k >= n - 1) return ys[n - 1];
    const a = ys[k], b = ys[k + 1];
    if (a == null || b == null) return a == null ? b : a;
    return a + (b - a) * (t - xs[k]) / Math.max(xs[k + 1] - xs[k], 1e-9);
  }
  function el(tag, cls, parent, text) {
    const e = document.createElement(tag);
    if (cls) e.className = cls;
    if (text != null) e.textContent = text;
    if (parent) parent.appendChild(e);
    return e;
  }
  function svg(tag, attrs, parent) {
    const e = document.createElementNS(SVGNS, tag);
    for (const k in attrs) e.setAttribute(k, attrs[k]);
    if (parent) parent.appendChild(e);
    return e;
  }
  function fmtT(t) { return (t < 0 ? '−' : '+') + Math.abs(t).toFixed(3); }
  function phaseAt(t) {
    const ph = S.d ? S.d.phases : [];
    for (const p of ph) if (t >= p.start && t <= p.end) return p.name;
    return ph.length ? (t < ph[0].start ? ph[0].name : ph[ph.length - 1].name) : 'address';
  }
  function setupCanvas(cv) {
    const r = cv.getBoundingClientRect(), dpr = window.devicePixelRatio || 1;
    const w = Math.max(10, Math.round(r.width)), h = Math.max(10, Math.round(r.height));
    if (cv.width !== w * dpr || cv.height !== h * dpr) { cv.width = w * dpr; cv.height = h * dpr; }
    const ctx = cv.getContext('2d');
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    return { ctx, w, h };
  }

  // ------------------------------------------------------------------ data prep
  function prepare(d) {
    const R = S.ui.rows, n = d.t.length;
    S.rowT = [];
    for (let a = 0; a < R; a++) {
      const arr = new Float64Array(n);
      for (let k = 0; k < n; k++) arr[k] = d.ts[k] + (a + 0.5) / R * (d.te[k] - d.ts[k]);
      S.rowT.push(arr);
    }
    S.frames = d.nodes.map(f => Float32Array.from(f));
    if (S.smooth === 'light' && n > 2) {       // 3-tap [1 2 1]/4 across frames
      const src = S.frames, out = src.map(f => f.slice());
      for (let k = 1; k < n - 1; k++)
        for (let i = 0; i < src[k].length; i++) out[k][i] = 0.25 * src[k - 1][i] + 0.5 * src[k][i] + 0.25 * src[k + 1][i];
      S.frames = out;
    }
  }

  function nodesAt(t) {
    const R = S.ui.rows, Cn = S.ui.cols, F = S.frames, n = F.length;
    const out = new Float32Array(R * Cn);
    for (let a = 0; a < R; a++) {
      const rt = S.rowT[a];
      let k = bsearch(rt, t), f;
      if (k < 0) { k = 0; f = 0; } else if (k >= n - 1) { k = Math.max(0, n - 2); f = n > 1 ? 1 : 0; }
      else f = (t - rt[k]) / Math.max(rt[k + 1] - rt[k], 1e-9);
      const A = F[k], B = F[Math.min(k + 1, n - 1)];
      for (let b = 0; b < Cn; b++) { const i = a * Cn + b; out[i] = A[i] + (B[i] - A[i]) * f; }
    }
    return out;
  }

  // ------------------------------------------------------------------ golfer
  // Keyframes by swing progress p (0 address, 1 top, 2 impact, 3 finish), right-handed,
  // face-on view. Angles in degrees, positive = toward the viewer's left (trail side).
  //        p     arm   club  torso  hipShift knee  heel  tilt
  const KF = [
    [0.00,   -2,    3,    0,     0,     0,    0,    8],
    [0.45,   50,   95,   45,     4,     2,    0,    6],
    [0.80,  105,  190,   80,     7,     3,    0,    5],
    [1.00,  125,  255,   92,     6,     3,    0,    5],
    [1.35,   90,  190,   65,    -4,    -2,    0,   10],
    [1.70,   35,   75,   30,   -10,    -6,    0,   14],
    [2.00,   -8,    4,   12,   -13,    -8,  0.2,   16],
    [2.35,  -65, -105,  -45,   -16,   -10,  0.5,    9],
    [2.70, -120, -200,  -85,   -18,   -12,  0.9,    1],
    [3.00, -140, -235, -100,   -19,   -12,  1.0,   -4],
  ];
  function pose(p) {
    p = Math.max(0, Math.min(3, p));
    let i = 0;
    while (i < KF.length - 2 && p > KF[i + 1][0]) i++;
    const a = KF[i], b = KF[i + 1];
    let u = (p - a[0]) / (b[0] - a[0]);
    u = u * u * (3 - 2 * u);
    const v = a.map((x, j) => x + (b[j] - x) * u);
    return { arm: v[1], club: v[2], rot: v[3], shift: v[4], knee: v[5], heel: v[6], tilt: v[7] };
  }
  const rad = d => d * Math.PI / 180;
  const GW = 320, GH = 380, GROUND = 344, X0 = 160;
  function skeleton(p) {
    const q = pose(p);
    const hip = { x: X0 - q.shift, y: 226 };
    const neck = { x: hip.x - Math.sin(rad(q.tilt)) * 86, y: hip.y - Math.cos(rad(q.tilt)) * 86 };
    const hw = 7 + 27 * Math.abs(Math.cos(rad(q.rot)));
    const leadSh = { x: neck.x + hw, y: neck.y + 4 }, trailSh = { x: neck.x - hw, y: neck.y + 4 };
    const head = { x: neck.x - Math.sin(rad(q.tilt)) * 20 + 2, y: neck.y - 22 };
    const piv = { x: neck.x, y: neck.y + 6 };
    const hands = { x: piv.x - 80 * Math.sin(rad(q.arm)), y: piv.y + 80 * Math.cos(rad(q.arm)) };
    const club = { x: hands.x - 124 * Math.sin(rad(q.club)), y: hands.y + 124 * Math.cos(rad(q.club)) };
    const hwh = 6 + 9 * Math.abs(Math.cos(rad(q.rot / 2)));
    const leadHip = { x: hip.x + hwh, y: hip.y }, trailHip = { x: hip.x - hwh, y: hip.y };
    const leadFoot = { x: X0 + 40, y: GROUND }, trailFoot = { x: X0 - 40, y: GROUND - q.heel * 10 };
    const leadKnee = { x: leadFoot.x - 4 - q.knee, y: 288 }, trailKnee = { x: trailFoot.x + 6 - q.knee * 1.3, y: 288 + q.heel * 4 };
    return { q, hip, neck, head, leadSh, trailSh, hands, club, leadHip, trailHip, leadFoot, trailFoot, leadKnee, trailKnee };
  }
  function elbow(sh, hand, up, lo, out) {
    const dx = hand.x - sh.x, dy = hand.y - sh.y, d = Math.hypot(dx, dy) || 1;
    if (d >= up + lo) return { x: sh.x + dx * up / d, y: sh.y + dy * up / d };
    const a = (up * up - lo * lo + d * d) / (2 * d), h = Math.sqrt(Math.max(0, up * up - a * a));
    const mx = sh.x + dx * a / d, my = sh.y + dy * a / d;
    const c1 = { x: mx + h * dy / d, y: my - h * dx / d }, c2 = { x: mx - h * dy / d, y: my + h * dx / d };
    return (c1.y > c2.y) === !out ? c1 : c2;    // elbow below the arm line unless `out`
  }

  function buildGolfer() {
    const host = document.getElementById('golfer-host');
    host.innerHTML = '';
    const head = el('div', 'golfer-head', host);
    E.gTitle = el('div', 'golfer-title', head, 'No swing loaded');
    E.gBadges = el('div', 'golfer-badges', head);
    E.gPhase = el('div', 'golfer-phase', host, 'ADDRESS');
    const s = svg('svg', { viewBox: `0 0 ${GW} ${GH}`, class: 'golfer-svg', preserveAspectRatio: 'xMidYMid meet' }, host);
    E.gSvg = s;
    svg('rect', { x: 20, y: GROUND, width: GW - 40, height: 6, rx: 3, fill: '#222831' }, s);
    svg('rect', { x: 90, y: GROUND - 2, width: 140, height: 4, rx: 2, fill: '#2c3540' }, s);
    const g = svg('g', {}, s);
    E.gRoot = g;
    E.gTrail = svg('polyline', { fill: 'none', stroke: C.accent, 'stroke-width': 3, 'stroke-opacity': 0.35, 'stroke-linecap': 'round' }, g);
    const limb = (w, col) => svg('polyline', { fill: 'none', stroke: col || '#c9d1db', 'stroke-width': w, 'stroke-linecap': 'round', 'stroke-linejoin': 'round' }, g);
    E.legT = limb(9, '#a9b2bd'); E.legL = limb(9);
    E.torso = limb(13);
    E.armT = limb(7, '#a9b2bd'); E.armL = limb(7);
    E.headC = svg('circle', { r: 15, fill: '#c9d1db' }, g);
    E.club = svg('line', { stroke: '#e8edf3', 'stroke-width': 2.5, 'stroke-linecap': 'round' }, g);
    E.clubHead = svg('line', { stroke: '#e8edf3', 'stroke-width': 6, 'stroke-linecap': 'round' }, g);
    E.hands = svg('circle', { r: 5, fill: C.accent }, g);
    E.ball = svg('circle', { r: 4.5, fill: '#ffffff' }, g);
    E.gNote = el('div', 'golfer-note', host);
  }
  const pts = arr => arr.map(p => `${p.x.toFixed(1)},${p.y.toFixed(1)}`).join(' ');

  function drawGolfer(p, t, progFn) {
    const k = skeleton(p);
    const hand = S.d && !S.live ? S.d.handedness : (S.liveData && S.liveData.handedness) || S.ui.handedness;
    E.gRoot.setAttribute('transform', hand === 'left' ? `translate(${GW},0) scale(-1,1)` : '');
    E.legL.setAttribute('points', pts([k.leadHip, k.leadKnee, k.leadFoot, { x: k.leadFoot.x + 12, y: GROUND }]));
    E.legT.setAttribute('points', pts([k.trailHip, k.trailKnee, k.trailFoot, { x: k.trailFoot.x - 12 + k.q.heel * 8, y: GROUND - k.q.heel * 2 }]));
    E.torso.setAttribute('points', pts([k.hip, k.neck]));
    E.armL.setAttribute('points', pts([k.leadSh, elbow(k.leadSh, k.hands, 41, 41, false), k.hands]));
    E.armT.setAttribute('points', pts([k.trailSh, elbow(k.trailSh, k.hands, 41, 41, false), k.hands]));
    E.headC.setAttribute('cx', k.head.x); E.headC.setAttribute('cy', k.head.y);
    E.hands.setAttribute('cx', k.hands.x); E.hands.setAttribute('cy', k.hands.y);
    E.club.setAttribute('x1', k.hands.x); E.club.setAttribute('y1', k.hands.y);
    E.club.setAttribute('x2', k.club.x); E.club.setAttribute('y2', k.club.y);
    const dx = k.club.x - k.hands.x, dy = k.club.y - k.hands.y, dl = Math.hypot(dx, dy) || 1;
    E.clubHead.setAttribute('x1', k.club.x); E.clubHead.setAttribute('y1', k.club.y);
    E.clubHead.setAttribute('x2', k.club.x - dy / dl * 11); E.clubHead.setAttribute('y2', k.club.y + dx / dl * 11);
    // club-head trail over the last ~0.12 s of real time
    if (progFn && S.playing) {
      const tr = [];
      for (let j = 10; j >= 0; j--) tr.push(skeleton(progFn(t - j * 0.012)).club);
      E.gTrail.setAttribute('points', pts(tr));
    } else E.gTrail.setAttribute('points', '');
    const ball0 = skeleton(0).club;
    const bx = ball0.x + 8 + (t > 0 ? t * 900 : 0), by = GROUND - 5 - (t > 0 ? t * 160 : 0);
    E.ball.setAttribute('cx', bx); E.ball.setAttribute('cy', by);
    E.ball.setAttribute('visibility', bx < GW + 10 ? 'visible' : 'hidden');
  }

  // ------------------------------------------------------------------ heat map
  function buildHeat() {
    const host = document.getElementById('heat-host');
    host.innerHTML = '';
    const head = el('div', 'panel-head', host);
    el('div', 'panel-title', head, 'Grip pressure');
    E.heatSub = el('div', 'panel-sub', head, '% of calibrated range');
    E.heatCv = el('canvas', 'heat-canvas', host);
    E.heatTip = el('div', 'tip', host);
    const bar = el('div', 'cbar', host);
    E.cbarCv = el('canvas', 'cbar-canvas', bar);
    const sens = el('div', 'sens', bar);
    el('span', 'muted', sens, 'Sensitivity');
    E.sensDown = el('button', 'mini', sens, '−');
    E.sensUp = el('button', 'mini', sens, '+');
    E.sensDown.title = 'Less sensitive (−)'; E.sensUp.title = 'More sensitive (+)';
    E.sensUp.onclick = () => setSens(S.sens * 0.7);
    E.sensDown.onclick = () => setSens(S.sens / 0.7);
    E.heatCv.addEventListener('mousemove', heatHover);
    E.heatCv.addEventListener('mouseleave', () => { E.heatTip.style.display = 'none'; });
  }
  function setSens(v) { S.sens = Math.max(5, Math.min(120, v)); S.dirty = true; }

  function heatGeom(w, h) {
    const ui = S.ui, padX = 46, padTop = 26, padBot = 26;
    const sc = Math.min((w - padX - 14) / ui.top_w, (h - padTop - padBot) / ui.length);
    const ox = padX + (w - padX - 14 - ui.top_w * sc) / 2 + ui.top_w * sc / 2;
    return { sc, ox, oy: padTop };
  }
  function drawHeat(vals) {
    const ui = S.ui, { ctx, w, h } = setupCanvas(E.heatCv), G = heatGeom(w, h);
    S.heatVals = vals; S.heatG = G;
    ctx.clearRect(0, 0, w, h);
    const X = x => G.ox + x * G.sc, Y = y => G.oy + y * G.sc;
    const db = ui.deadband || 0;
    ui.cells.forEach((poly, i) => {
      let v = vals ? vals[ui.node_index[i]] : 0;
      if (v < db) v = 0;
      const f = v / S.sens;
      ctx.beginPath();
      poly.forEach(([x, y], j) => (j ? ctx.lineTo(X(x), Y(y)) : ctx.moveTo(X(x), Y(y))));
      ctx.closePath();
      ctx.fillStyle = rampColor(f);
      ctx.fill();
      ctx.lineWidth = 2; ctx.strokeStyle = C.panel; ctx.stroke();
      if (S.numbers && vals) {
        const cx = poly.reduce((s, p) => s + p[0], 0) / 4, cy = poly.reduce((s, p) => s + p[1], 0) / 4;
        ctx.fillStyle = lum(f) ? '#0b0b0b' : '#e6ebf0';
        ctx.font = '600 10px system-ui, -apple-system, sans-serif';
        ctx.textAlign = 'center'; ctx.textBaseline = 'middle';
        ctx.fillText(Math.round(Math.max(0, v)), X(cx), Y(cy));
      }
    });
    // ends + lead/trail divider
    ctx.fillStyle = C.text2; ctx.font = '600 10px system-ui, -apple-system, sans-serif';
    ctx.textAlign = 'center'; ctx.textBaseline = 'bottom';
    ctx.fillText('BUTT END', X(0), Y(0) - 6);
    ctx.textBaseline = 'top';
    ctx.fillText('CLUB-HEAD END', X(0), Y(ui.length) + 6);
    const ys = ui.split_row * ui.length / ui.rows;
    const wd = ui.top_w + (ui.bottom_w - ui.top_w) * ys / ui.length;
    ctx.setLineDash([4, 4]); ctx.strokeStyle = 'rgba(236,239,243,0.55)'; ctx.lineWidth = 1.2;
    ctx.beginPath(); ctx.moveTo(X(-wd / 2) - 8, Y(ys)); ctx.lineTo(X(wd / 2) + 8, Y(ys)); ctx.stroke();
    ctx.setLineDash([]);
    const side = (label, y0, y1) => {
      const yc = (y0 + y1) / 2, wc = ui.top_w + (ui.bottom_w - ui.top_w) * yc / ui.length;
      ctx.save(); ctx.translate(X(-wc / 2) - 14, Y(yc)); ctx.rotate(-Math.PI / 2);
      ctx.textAlign = 'center'; ctx.textBaseline = 'middle'; ctx.fillStyle = C.text2;
      ctx.font = '600 10px system-ui, -apple-system, sans-serif';
      ctx.fillText(label.toUpperCase(), 0, 0); ctx.restore();
    };
    const hand = S.d && !S.live ? S.d.handedness : (S.liveData && S.liveData.handedness) || ui.handedness;
    const [leadName, trailName] = hand === 'left' ? ['Right', 'Left'] : ['Left', 'Right'];
    side(`Lead · ${leadName} hand`, 0, ys);
    side(`Trail · ${trailName} hand`, ys, ui.length);
    drawCbar();
  }
  function drawCbar() {
    const key = S.sens + ':' + E.cbarCv.clientWidth;
    if (S.cbarKey === key) return;
    S.cbarKey = key;
    const { ctx, w, h } = setupCanvas(E.cbarCv);
    ctx.clearRect(0, 0, w, h);
    const x0 = 4, x1 = w - 4, bh = 8;
    for (let x = x0; x <= x1; x++) { ctx.fillStyle = rampColor((x - x0) / (x1 - x0)); ctx.fillRect(x, 2, 1.5, bh); }
    ctx.fillStyle = C.text2; ctx.font = '10px system-ui, -apple-system, sans-serif'; ctx.textBaseline = 'top';
    ctx.textAlign = 'left'; ctx.fillText('0%', x0, bh + 5);
    ctx.textAlign = 'center'; ctx.fillText(Math.round(S.sens / 2) + '%', (x0 + x1) / 2, bh + 5);
    ctx.textAlign = 'right'; ctx.fillText(Math.round(S.sens) + '%+', x1, bh + 5);
  }
  function heatHover(ev) {
    if (!S.heatG) return;
    const r = E.heatCv.getBoundingClientRect(), G = S.heatG;
    const mx = (ev.clientX - r.left - G.ox) / G.sc, my = (ev.clientY - r.top - G.oy) / G.sc;
    const ui = S.ui;
    let hit = -1;
    ui.cells.forEach((poly, i) => {
      let inside = false;
      for (let a = 0, b = 3; a < 4; b = a++) {
        const [xa, ya] = poly[a], [xb, yb] = poly[b];
        if ((ya > my) !== (yb > my) && mx < (xb - xa) * (my - ya) / (yb - ya) + xa) inside = !inside;
      }
      if (inside) hit = i;
    });
    if (hit < 0) { E.heatTip.style.display = 'none'; return; }
    const idx = ui.node_index[hit], a = Math.floor(idx / ui.cols), b = idx % ui.cols;
    const v = S.heatVals ? S.heatVals[idx] : null;
    const fromButt = ui.a0_at_butt ? a : ui.rows - 1 - a;
    const hand = fromButt < ui.split_row ? 'lead' : 'trail';
    E.heatTip.innerHTML = `<b>A${a} · B${b}</b> <span class="muted">${hand}</span><br>${v == null ? '–' : Math.max(0, v).toFixed(0) + '%'}`;
    E.heatTip.style.display = 'block';
    E.heatTip.style.left = (ev.clientX - r.left + 12) + 'px';
    E.heatTip.style.top = (ev.clientY - r.top + 12) + 'px';
  }

  // ------------------------------------------------------------------ gauge
  function buildGauge() {
    const host = document.getElementById('gauge-host');
    host.innerHTML = '';
    const top = el('div', 'g-top', host);
    el('div', 'g-kicker', top, 'Total grip pressure');
    const row = el('div', 'g-numrow', top);
    E.gNum = el('span', 'g-num', row, '–');
    el('span', 'g-unit', row, '%');
    E.gState = el('div', 'g-state', top);
    E.gBar = bar(host, true);
    const scale = el('div', 'g-scale', host);
    el('span', '', scale, 'Too light');
    E.gSweet = el('span', 'g-sweet', scale, 'Sweet spot');
    el('span', '', scale, 'Too tight');
    E.gPhaseNote = el('div', 'g-phase-note', host);
    const hands = el('div', 'g-hands', host);
    E.hLead = handRow(hands, 'Lead hand', C.lead);
    E.hTrail = handRow(hands, 'Trail hand', C.trail);
    const tiles = el('div', 'g-tiles', host);
    E.tShare = tile(tiles, 'Lead share', 'of grip force now');
    E.tSteady = tile(tiles, 'Steadiness', 'drift from address');
    E.tZone = tile(tiles, 'In sweet spot', 'share of this swing');
    E.tPeak = tile(tiles, 'Peak total', 'this swing');
  }
  function bar(parent, big) {
    const b = el('div', 'g-bar' + (big ? ' big' : ''), parent);
    const fill = el('div', 'g-grad', b);
    const mk = el('div', 'g-marker', b);
    return { b, fill, mk };
  }
  function handRow(parent, label, col) {
    const r = el('div', 'h-row', parent);
    const l = el('div', 'h-label', r);
    const sw = el('span', 'swatch', l); sw.style.background = col;
    el('span', '', l, label);
    const v = el('span', 'h-val', l, '–');
    const st = el('span', 'h-state', l, '');
    return { bar: bar(r, false), v, st };
  }
  function tile(parent, label, sub) {
    const t = el('div', 'tile', parent);
    el('div', 'tile-label', t, label);
    const v = el('div', 'tile-val', t, '–');
    el('div', 'tile-sub', t, sub);
    return v;
  }
  const SCALE = 110;
  function paintBar(B, v, band) {
    const pct = x => Math.max(0, Math.min(100, x / SCALE * 100));
    if (band) {
      const lo = pct(band[0]), hi = pct(band[1]);
      B.fill.style.background = `linear-gradient(90deg, ${C.crit} 0%, ${C.warn} ${Math.max(0, lo - 7)}%, ${C.good} ${lo}%, ${C.good} ${hi}%, ${C.warn} ${Math.min(100, hi + 7)}%, ${C.crit} 100%)`;
    } else B.fill.style.background = '#2c323b';
    if (v == null || !isFinite(v)) { B.mk.style.display = 'none'; return null; }
    B.mk.style.display = 'block';
    B.mk.style.left = pct(v) + '%';
    if (!band) return null;
    return v < band[0] ? 'low' : v > band[1] ? 'high' : 'ok';
  }
  const STATE = { ok: ['●', 'In sweet spot', C.good], low: ['▼', 'Too light', C.warn], high: ['▲', 'Too tight', C.crit] };
  function stateHtml(s) { if (!s) return ''; const [i, txt, col] = STATE[s]; return `<span style="color:${col}">${i}</span> ${txt}`; }

  function drawGauge(phase, tot, lead, trail, share, swingMetrics, phaseLabel) {
    const bands = (S.d && S.d.bands) || S.ui.bands, b = bands[phase] || {};
    E.gNum.textContent = tot == null ? '–' : Math.round(tot);
    const st = paintBar(E.gBar, tot, b.total);
    E.gState.innerHTML = stateHtml(st);
    if (b.total) {
      E.gSweet.style.visibility = 'visible';
      E.gSweet.style.left = ((b.total[0] + b.total[1]) / 2 / SCALE * 100) + '%';
      E.gPhaseNote.textContent = `${phaseLabel} band: ${b.total[0]}–${b.total[1]}% (placeholder)`;
    } else { E.gSweet.style.visibility = 'hidden'; E.gPhaseNote.textContent = phaseLabel; }
    for (const [H, v, bd] of [[E.hLead, lead, b.lead], [E.hTrail, trail, b.trail]]) {
      H.v.textContent = v == null ? '–' : Math.round(v) + '%';
      H.st.innerHTML = stateHtml(paintBar(H.bar, v, bd));
    }
    E.tShare.textContent = share == null || !isFinite(share) ? '–' : Math.round(share * 100) + '%';
    const m = swingMetrics;
    E.tSteady.textContent = m ? Math.round(m.steadiness.score) : '–';
    E.tZone.textContent = m && m.sweet_spot_fraction.total != null ? Math.round(m.sweet_spot_fraction.total * 100) + '%' : '–';
    E.tPeak.textContent = m ? Math.round(m.peak_total_pct) + '%' : '–';
  }

  // ------------------------------------------------------------------ transport
  function buildTransport() {
    const host = document.getElementById('transport-host');
    host.innerHTML = '';
    const tp = el('div', 'transport', host);
    E.play = el('button', 'tp-play', tp, '▶');
    E.play.title = 'Play / pause (space)';
    E.play.onclick = togglePlay;
    const sp = el('div', 'speeds', tp);
    E.speedBtns = SPEEDS.map((s, i) => {
      const b = el('button', 'seg' + (s === S.speed ? ' on' : ''), sp, s + '×');
      b.title = `${s}× real time (${i + 1})`;
      b.onclick = () => setSpeed(s);
      return b;
    });
    const tm = el('div', 'tp-time', tp);
    E.time = el('span', 'tp-t', tm, '–');
    el('span', 'muted', tm, ' s');
    const sc = el('div', 'tp-scrub', tp);
    E.range = el('input', 'tp-range', sc);
    Object.assign(E.range, { type: 'range', min: -2, max: 1, step: 0.001, value: -2 });
    E.ticks = el('canvas', 'tp-ticks', sc);
    E.range.addEventListener('input', () => {
      if (!S.d) return;
      touch();
      if (S.playing) { S.playing = false; S.wasPlaying = true; }
      S.t = parseFloat(E.range.value); S.dirty = true;
    });
    const op = el('div', 'tp-opts', tp);
    E.smoothBtn = el('button', 'btn small', op, '');
    E.smoothBtn.onclick = () => { S.smooth = S.smooth === 'off' ? 'light' : 'off'; if (S.d) prepare(S.d); S.dirty = true; syncButtons(); };
    E.numBtn = el('button', 'btn small', op, 'Numbers');
    E.numBtn.title = 'Show values on cells (n)';
    E.numBtn.onclick = () => { S.numbers = !S.numbers; S.dirty = true; syncButtons(); };
    syncButtons();
  }
  function syncButtons() {
    E.smoothBtn.textContent = 'Smoothing: ' + S.smooth;
    E.smoothBtn.classList.toggle('on', S.smooth !== 'off');
    E.numBtn.classList.toggle('on', S.numbers);
    E.speedBtns.forEach((b, i) => b.classList.toggle('on', SPEEDS[i] === S.speed));
    E.play.textContent = S.playing ? '❚❚' : '▶';
    const live = document.getElementById('btn-live');
    if (live) { live.classList.toggle('on', S.live); live.textContent = S.live ? 'Live view: on' : 'Live view'; }
    E.play.disabled = !S.d || S.live;
    E.range.disabled = !S.d || S.live;
  }
  function touch() { S.lastInteract = Date.now(); }
  function setSpeed(s) { S.speed = s; touch(); syncButtons(); }
  function togglePlay() {
    if (!S.d || S.live) return;
    touch();
    if (!S.playing && S.t >= S.d.t_max - 1e-6) S.t = S.d.t_min;
    S.playing = !S.playing; S.wasPlaying = false; S.lastTs = null; syncButtons();
  }
  function step(dir) {
    if (!S.d) return;
    touch();
    S.playing = false;
    const t = S.d.t;                                   // jump to the next / previous real sample
    if (dir > 0) S.t = t[Math.min(bsearch(t, S.t + 1e-6) + 1, t.length - 1)];
    else S.t = t[Math.max(bsearch(t, S.t - 1e-6), 0)];
    S.dirty = true; syncButtons();
  }
  function drawTicks() {
    const { ctx, w, h } = setupCanvas(E.ticks);
    ctx.clearRect(0, 0, w, h);
    if (!S.d) return;
    const inset = 8, X = t => inset + (t - S.d.t_min) / (S.d.t_max - S.d.t_min) * (w - 2 * inset);
    for (const p of S.d.phases) {
      ctx.fillStyle = 'rgba(255,255,255,0.05)';
      if (S.d.phases.indexOf(p) % 2) ctx.fillRect(X(p.start), 0, X(p.end) - X(p.start), h);
    }
    ctx.fillStyle = 'rgba(236,239,243,0.55)';
    for (const t of S.d.t) ctx.fillRect(Math.round(X(t)), 2, 1, h - 6);
    ctx.fillStyle = C.text;
    ctx.fillRect(Math.round(X(0)) - 1, 0, 2, h);
  }

  // ------------------------------------------------------------------ playhead
  function chartDiv() { return document.querySelector('#pressure-chart .js-plotly-plot'); }
  function updatePlayhead(t) {
    const wrap = document.getElementById('chart-wrap'), gd = chartDiv();
    if (!wrap) return;
    if (!E.head || !wrap.contains(E.head)) { E.head = el('div', 'playhead', wrap); }
    const fl = gd && gd._fullLayout;
    if (!S.d || S.live || !fl || !fl.xaxis || !fl.xaxis.l2p) { E.head.style.display = 'none'; return; }
    if (!gd._swingBound && gd.on) {
      gd.on('plotly_click', e => { if (e && e.points && e.points.length) seek(e.points[0].x); });
      gd._swingBound = true;
    }
    const wr = wrap.getBoundingClientRect(), gr = gd.getBoundingClientRect();
    const x = fl.xaxis._offset + fl.xaxis.l2p(t);
    E.head.style.display = 'block';
    E.head.style.left = (gr.left - wr.left + x) + 'px';
    E.head.style.top = (gr.top - wr.top + fl.yaxis._offset) + 'px';
    E.head.style.height = fl.yaxis._length + 'px';
  }
  function seek(t) {
    if (!S.d) return;
    touch();
    S.playing = false; S.t = Math.max(S.d.t_min, Math.min(S.d.t_max, t)); S.dirty = true; syncButtons();
  }

  // ------------------------------------------------------------------ render
  function render() {
    if (!S.ui) return;
    if (S.live) return renderLive();
    if (!S.d) return renderEmpty();
    const d = S.d, t = S.t;
    const progFn = x => interp(d.prog_t, d.prog, x);
    const ph = phaseAt(t), label = S.ui.phase_labels[ph];
    drawHeat(nodesAt(t));
    drawGauge(ph, interp(d.t, d.total, t), interp(d.t, d.lead, t), interp(d.t, d.trail, t),
              interp(d.t, d.share, t), d.metrics, label);
    drawGolfer(progFn(t), t, progFn);
    E.gPhase.textContent = label.toUpperCase();
    E.time.textContent = fmtT(t);
    if (document.activeElement !== E.range) E.range.value = t;
    updatePlayhead(t);
  }
  function renderEmpty() {
    drawHeat(null);
    drawGauge('address', null, null, null, null, null, 'No swing loaded');
    drawGolfer(0, -1, null);
    E.gTitle.textContent = 'No swing loaded';
    E.gBadges.innerHTML = '';
    E.gPhase.textContent = '';
    E.time.textContent = '–';
    E.gNote.textContent = 'Make a swing, pick one from the list, or turn on Live view.';
    drawTicks();
    updatePlayhead(0);
  }
  function renderLive() {
    const L = S.liveData;
    E.gTitle.textContent = 'Live grip';
    E.gPhase.textContent = 'LIVE';
    E.time.textContent = '–';
    if (!L || !L.has_data || !L.nodes) {
      drawHeat(null);
      drawGauge('address', null, null, null, null, null, 'Waiting for data…');
      E.gNote.textContent = L && L.status === 'down' ? 'Grip disconnected.' : 'Waiting for data…';
    } else {
      drawHeat(Float32Array.from(L.nodes));
      drawGauge('address', L.total, L.lead, L.trail, L.share, null, 'Live, compared with the address');
      E.gNote.textContent = `${L.fps ? L.fps.toFixed(0) + ' frames/s' : ''}${L.imu_hz ? ' · IMU ' + L.imu_hz.toFixed(0) + ' Hz' : ''}${L.calibrated ? '' : ' · uncalibrated'}`;
    }
    drawGolfer(0, -1, null);
    updatePlayhead(0);
  }

  function setLive(on) {
    S.live = on;
    if (on) {
      S.playing = false;
      const poll = () => fetch('/api/live').then(r => r.json()).then(j => { S.liveData = j; S.dirty = true; }).catch(() => {});
      poll();
      S.liveTimer = setInterval(poll, 70);
    } else {
      clearInterval(S.liveTimer); S.liveTimer = null;
      if (S.d) { E.gNote.textContent = ''; setHeader(S.d); }
    }
    syncButtons(); S.dirty = true;
  }
  function setHeader(d) {
    E.gTitle.textContent = `Swing #${d.number} · ${d.player}`;
    E.gBadges.innerHTML = '';
    if (d.source && d.source !== 'live') el('span', 'badge', E.gBadges, d.source === 'synthetic' ? 'SYNTHETIC' : 'REPLAY');
    if (!d.calibrated) el('span', 'badge warn', E.gBadges, 'UNCALIBRATED');
    const ev = d.events;
    E.gNote.textContent = `Backswing ${ev.backswing_s.toFixed(2)} s · downswing ${ev.downswing_s.toFixed(2)} s · ` +
      `tempo ${(ev.backswing_s / ev.downswing_s).toFixed(1)}:1 · impact by ${ev.impact.method.replace(/_/g, ' ')}` +
      (ev.gyro_clipped ? ' · gyro clipped' : '');
  }

  function loop(ts) {
    if (S.playing && S.d && !S.live) {
      const dt = S.lastTs == null ? 0 : Math.min(0.1, (ts - S.lastTs) / 1000);
      S.t += dt * S.speed;
      if (S.t >= S.d.t_max) { S.t = S.d.t_max; S.playing = false; syncButtons(); }
      S.dirty = true;
    }
    S.lastTs = ts;
    if (S.dirty) {
      S.dirty = false;
      const r0 = performance.now();
      try { render(); } catch (e) { console.error(e); }
      S.renderMs = 0.9 * (S.renderMs || 0) + 0.1 * (performance.now() - r0);
    }
    requestAnimationFrame(loop);
  }

  // ------------------------------------------------------------------ public API
  const P = window.SwingPlayer = {};
  P.load = function (d) {
    if (!S.ui) { S.pending = d; return; }
    S.d = d || null;
    if (S.live && d) setLive(false);
    if (!d) { S.playing = false; syncButtons(); S.dirty = true; return; }
    prepare(d);
    E.range.min = d.t_min; E.range.max = d.t_max;
    S.t = d.t_min; S.playing = true; S.lastTs = null;
    setHeader(d);
    drawTicks();
    syncButtons();
    S.dirty = true;
  };
  P.state = () => ({ t: S.t, playing: S.playing, speed: S.speed, live: S.live, id: S.d && S.d.id,
                     smooth: S.smooth, sens: S.sens, renderMs: S.renderMs });
  P.seek = seek;
  // True while the viewer is using the player (live view, or touched it in the last
  // 15 s); auto-load of new swings waits until then.
  P.busy = () => S.live || Date.now() - S.lastInteract < 15000;

  async function init() {
    try { S.ui = await (await fetch('/api/ui')).json(); } catch (e) { setTimeout(init, 500); return; }
    S.sens = S.ui.sensitivity; S.smooth = S.ui.smoothing;
    for (let i = 0; i < 256; i++) LUT.push(rampExact(i / 255));
    buildGolfer(); buildHeat(); buildGauge(); buildTransport();
    document.addEventListener('click', e => { if (e.target.closest && e.target.closest('#btn-live')) setLive(!S.live); });
    document.addEventListener('keydown', e => {
      if (e.target && (e.target.tagName === 'INPUT' && e.target.type !== 'range' || e.target.tagName === 'TEXTAREA')) return;
      if (e.key === ' ') { e.preventDefault(); togglePlay(); }
      else if (e.key === 'ArrowRight') step(1);
      else if (e.key === 'ArrowLeft') step(-1);
      else if (e.key >= '1' && e.key <= '4') setSpeed(SPEEDS[+e.key - 1]);
      else if (e.key === 'n') { S.numbers = !S.numbers; S.dirty = true; syncButtons(); }
      else if (e.key === '+' || e.key === '=') setSens(S.sens * 0.7);
      else if (e.key === '-' || e.key === '_') setSens(S.sens / 0.7);
      else if ((e.key === 'r' || e.key === 'R') && !e.repeat) {   // Record swing / Stop
        const b = document.getElementById('btn-record'); if (b) b.click();
      }
    });
    window.addEventListener('resize', () => { S.dirty = true; if (S.d) drawTicks(); });
    if (S.pending !== undefined) P.load(S.pending);
    S.dirty = true;
    requestAnimationFrame(loop);
  }
  (function whenReady() {
    if (document.getElementById('golfer-host') && document.getElementById('transport-host')) init();
    else setTimeout(whenReady, 80);
  })();
})();
