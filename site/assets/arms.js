// Poses the two arms about the joint axes of the CAD model. The leader is moved, the follower copies it.
// Units: cm and degrees.
const L = window.landmark, calm = matchMedia('(prefers-reduced-motion: reduce)'), D = Math.PI / 180;
const { chain: CHAIN, tip: TIP, joints: JOINTS, poses: POSES, cables: CABLES } = JSON.parse(document.getElementById('arms').textContent);
// where each arm stands: a turn about Z, then a shift
const STAND = { f: [180, -14, 6], l: [-90, 14, 8.2] };
const lead = POSES.home.slice(), copy = lead.slice(); let goal = lead.slice(), from = lead.slice(), t0 = 0, span = 1, apart = 0, apartTo = 0, apartFrom = 0;
let long = false, running = false, last = 0, n = 0, wired = true, laid = [0, 0, 0], short = false;
const LINKS = { f: [], l: [] }, WIRES = {};

const mul = (a, b) => { const c = new Array(12); for (let i = 0; i < 3; i++) for (let j = 0; j < 4; j++) c[i * 4 + j] = a[i * 4] * b[j] + a[i * 4 + 1] * b[4 + j] + a[i * 4 + 2] * b[8 + j] + (j === 3 ? a[i * 4 + 3] : 0); return c; };
const shift = (x, y, z) => [1, 0, 0, x, 0, 1, 0, y, 0, 0, 1, z];
function turn([x, y, z], [px, py, pz], deg) {
  const c = Math.cos(deg * D), s = Math.sin(deg * D), t = 1 - c;
  const r = [t * x * x + c, t * x * y - s * z, t * x * z + s * y, t * x * y + s * z, t * y * y + c, t * y * z - s * x, t * x * z - s * y, t * y * z + s * x, t * z * z + c];
  return [r[0], r[1], r[2], px - r[0] * px - r[1] * py - r[2] * pz, r[3], r[4], r[5], py - r[3] * px - r[4] * py - r[5] * pz, r[6], r[7], r[8], pz - r[6] * px - r[7] * py - r[8] * pz];
}
const mm = p => p.map(v => v / 10);
function put(name, m) {
  const g = L.layers[name]?.group; if (!g) return; const k = .001;
  g.matrixAutoUpdate = false; g.matrix.set(m[0] * k, m[1] * k, m[2] * k, m[3], m[4] * k, m[5] * k, m[6] * k, m[7], m[8] * k, m[9] * k, m[10] * k, m[11], 0, 0, 0, 1); g.matrixWorldNeedsUpdate = true;
}
function place(arm, q) {
  const [az, x, y] = STAND[arm], chain = CHAIN[arm === 'f' && long ? 'fx' : arm], fwd = arm === 'f' ? [0, 1] : [1, 0]; let m = mul(shift(x, y, 0), turn([0, 0, 1], [0, 0, 0], az));
  for (let k = 0; k < 7; k++) {
    if (k) m = mul(m, turn(chain[k - 1].axis, mm(chain[k - 1].at), q[k - 1]));
    LINKS[arm][k] = m;
    // with the longer upper arm everything after the elbow is the same part, 4 cm further up
    const more = arm === 'f' && long && k > 2 ? 4 : 0;
    for (const s of ['', 's', 't']) {
      const name = arm + k + (arm === 'f' && k === 2 && long ? 'x' : '') + s;
      put(name, mul(m, shift(0, 0, more)));
      // every piece carries its own way out: parts along the arm, fasteners along their axis
      for (const n of L.layers[name]?.group?.children ?? []) { const o = n.userData.out; if (o) n.position.set(o[0] * apart * 100, o[1] * apart * 100, o[2] * apart * 100); }
    }
    if (k === 5 && arm === 'f') { const p = mm(TIP); p[2] += more; report([0, 4, 8].map(i => m[i] * p[0] + m[i + 1] * p[1] + m[i + 2] * p[2] + m[i + 3]), [x, y - 1.2]); }
  }
}

// The cables. Each has a fixed length: it leaves its plugs straight and hangs in one loop in between,
// the same curve as in the CAD model. They are drawn where the arms stand still.
const add = (p, d, k = 1) => p.map((v, i) => v + d[i] * k), gap = (p, q) => Math.hypot(p[0] - q[0], p[1] - q[1], p[2] - q[2]);
const unit = v => { const s = Math.hypot(...v) || 1; return v.map(c => c / s); }, cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const move = (m, p) => [0, 4, 8].map(i => m[i] * p[0] + m[i + 1] * p[1] + m[i + 2] * p[2] + m[i + 3]), swing = (m, v) => [0, 4, 8].map(i => m[i] * v[0] + m[i + 1] * v[1] + m[i + 2] * v[2]);
const long3 = c => c.reduce((s, p, i) => i ? s + gap(p, c[i - 1]) : 0, 0);
function hang(p, u, q, v, length) {
  const curve = h => { const c = add(p, u, h), d = add(q, v, h); return Array.from({ length: 29 }, (_, i) => { const t = i / 28, s = 1 - t; return p.map((a, k) => s ** 3 * a + 3 * t * s * s * c[k] + 3 * t * t * s * d[k] + t ** 3 * q[k]); }); };
  let lo = .4, hi = 60; if (long3(curve(lo)) > length) { short = true; return curve(lo); }
  for (let i = 0; i < 24; i++) { const mid = (lo + hi) / 2; if (long3(curve(mid)) < length) lo = mid; else hi = mid; }
  return curve(lo);
}
const paint = hex => [1, 3, 5].map(i => (parseInt(hex.slice(i, i + 2), 16) / 255) ** 2.2);
function draw(arm) {
  const some = L.layers[arm + '0'].group; if (!some) return; let sample; some.traverse(o => { sample ??= o.isMesh ? o : undefined; }); if (!sample) return;
  const at = [], normal = [], color = [], index = [], m = LINKS[arm];
  const point = (p, d, c) => { at.push(...p); normal.push(...d); color.push(...c); };
  for (const w of CABLES[arm === 'f' && long ? 'fx' : arm]) {
    const [a, b] = [w.a, w.b].map(e => ({ pts: e.pts.map(p => move(m[e.link], mm(p))), dir: swing(m[e.link], e.dir) }));
    const line = [...a.pts, ...(w.free == null ? [] : hang(a.pts.at(-1), a.dir, b.pts.at(-1), b.dir, w.free / 10)), ...b.pts.reverse()].filter((p, i, all) => !i || gap(p, all[i - 1]) > .01);
    const r = w.od / 20, c = paint(w.color); let side = cross(unit(add(line[1], line[0], -1)), [.31, .22, .92]);
    line.forEach((p, i) => {
      const t = unit(add(line[Math.min(i + 1, line.length - 1)], line[Math.max(i - 1, 0)], -1)), dot = side[0] * t[0] + side[1] * t[1] + side[2] * t[2];
      side = unit(add(side, t, -dot)); const up = cross(t, side), first = at.length / 3;
      for (let k = 0; k < 8; k++) { const f = k * Math.PI / 4, d = add(side.map(v => v * Math.cos(f)), up, Math.sin(f)); point(add(p, d, r), d, c); if (i) { const j = (k + 1) % 8, o = first - 8; index.push(o + k, o + j, first + k, o + j, first + j, first + k); } }
    });
    for (const e of [w.a, w.b]) if (e.plug) {
      const v = e.plug, z = swing(m[e.link], v.slice(3, 6)), x = swing(m[e.link], v.slice(6, 9)), y = cross(z, x), [wide, thick, deep] = [v[9] / 20, v[10] / 20, v[11] / 20], mid = add(move(m[e.link], mm(v.slice(0, 3))), z, deep), pc = paint(v[12]);
      for (const [n1, u1, v1, hn, hu, hv] of [[x, y, z, wide, thick, deep], [y, z, x, thick, deep, wide], [z, x, y, deep, wide, thick]]) for (const s of [1, -1]) {
        const o = at.length / 3, d = n1.map(q => q * s); for (const [f, g] of [[-1, -1], [1, -1], [1, 1], [-1, 1]]) point(add(add(add(mid, d, hn), u1, f * hu), v1, g * hv), d, pc);
        index.push(...(s > 0 ? [0, 1, 2, 0, 2, 3] : [0, 2, 1, 0, 3, 2]).map(q => q + o));
      }
    }
  }
  let mesh = WIRES[arm]; const Geometry = sample.geometry.constructor, F = sample.geometry.attributes.position.constructor;
  const g = new Geometry(); for (const [name, list] of [['position', at], ['normal', normal], ['color', color]]) g.setAttribute(name, new F(new Float32Array(list), 3)); g.setIndex(index);
  if (!mesh) { const one = Array.isArray(sample.material) ? sample.material[0] : sample.material; mesh = WIRES[arm] = new sample.constructor(g, new one.constructor({ vertexColors: true, roughness: .55 })); mesh.castShadow = mesh.receiveShadow = true; mesh.frustumCulled = false; some.parent.add(mesh); }
  else { mesh.geometry.dispose(); mesh.geometry = g; }
}
function cables(still) {
  short = false;
  for (const arm of ['f', 'l']) {
    const on = still && wired && L.layers[arm + '0'].goal > 0 && (apart === 0 || apart === apartTo); if (on) draw(arm);
    if (WIRES[arm]) { WIRES[arm].visible = on; WIRES[arm].position.set(...laid.map(v => v * apart)); }
  }
}
const where = document.getElementById('where');
function report(p, axis) {
  if (!where) return; const r = Math.hypot(p[0] - axis[0], p[1] - axis[1]), z = p[2];
  where.textContent = z < 0 ? 'The fingertip would be below the table.' : `Fingertip: ${r.toFixed(0)} cm from the base axis, ${z.toFixed(0)} cm above the table.` + (short && wired && !running ? ' The cables of the voltage reducer do not reach this far.' : '');
}
const sliders = [...document.querySelectorAll('[data-joint]')];
function apply() {
  place('l', lead); place('f', copy); cables(!running); if (short) place('f', copy);
  const s = L.layers.f0; if (s.cutGoal >= 1e5) s.cutGoal = s.planes[1].constant = 1e5 + (n++ % 1000); // fresh shadows
  sliders.forEach((e, i) => { if (document.activeElement !== e || running) e.value = Math.round(lead[i]); e.previousElementSibling.lastElementChild.textContent = Math.round(lead[i]) + '°'; });
  L.wake();
}
const ease = t => t < .5 ? 4 * t ** 3 : 1 - (2 - 2 * t) ** 3 / 2;
function frame(t) {
  running = false; const dt = Math.min(t - last, 60) / 1000; last = t;
  const k = calm.matches ? 1 : Math.max(0, Math.min((t - t0) / span, 1)), e = ease(k); apart = apartFrom + (apartTo - apartFrom) * e;
  let busy = k < 1; const c = calm.matches ? 1 : 1 - Math.exp(-dt / .16);
  for (let i = 0; i < 6; i++) { lead[i] = from[i] + (goal[i] - from[i]) * e; copy[i] += (lead[i] - copy[i]) * c; if (Math.abs(lead[i] - copy[i]) > .05) busy = true; else copy[i] = lead[i]; }
  running = busy; apply(); running = false; if (busy) run();
}
const run = () => { if (!running) { running = true; requestAnimationFrame(frame); } };
function aim(q, a = 0, ms = 1500) { from = lead.slice(); goal = q.slice(); apartFrom = apart; apartTo = a; t0 = last = performance.now(); span = ms; run(); }

// the longer upper arm stands in for the original one
function size(on) {
  if (on === long) return; long = on;
  document.querySelectorAll('[data-long]').forEach(b => b.setAttribute('aria-pressed', String((b.dataset.long === '1') === on)));
  for (const s of ['', 's', 't']) { const a = L.layers['f2' + s], b = L.layers['f2x' + s]; a.goal = on ? 0 : 1; b.goal = on ? 1 : 0; }
  L.enterLayers?.(); if (on) for (const k of ['f2x', 'f2xs', 'f2xt']) if (L.layers[k].state === 'idle') load(k);
  apply();
}
function load(k) { const b = document.querySelector(`[data-layer="${k}"]`); if (b) { b.checked = true; b.dispatchEvent(new Event('change')); } }

// on a wide screen the panel covers the left third: aim there, so that the arms stand beside it
function besides(v) { if (v.low && innerWidth <= 860) { L.goal.z = v.low; L.wake(); } // on a phone the text covers the lower half
  if (v.beside && innerWidth > 860) { [L.goal.x, L.goal.y, L.goal.z] = v.beside; L.goal.span = v.besideSpan; L.wake(); } }
if (L) {
  addEventListener('chapter', e => {
    const v = e.detail.view, on = v.show.includes('f2x'); long = on; document.querySelectorAll('[data-long]').forEach(b => b.setAttribute('aria-pressed', String((b.dataset.long === '1') === on)));
    laid = v.laid ?? [0, 0, 0]; aim(POSES[v.pose ?? 'home'], v.apart ?? 0);
    setTimeout(besides, 0, v);
  });
  sliders.forEach((e, i) => e.addEventListener('input', () => { goal = lead.slice(); goal[i] = +e.value; from = goal.slice(); apartFrom = apartTo = apart = 0; lead[i] = +e.value; last = performance.now(); run(); }));
  document.querySelectorAll('[data-pose]').forEach(b => b.addEventListener('click', () => aim(POSES[b.dataset.pose])));
  document.querySelectorAll('[data-long]').forEach(b => b.addEventListener('click', () => size(b.dataset.long === '1')));
  document.querySelectorAll('[data-cables]').forEach(b => b.addEventListener('click', () => { wired = !wired; b.setAttribute('aria-pressed', String(wired)); apply(); }));
  let seen = 0, tries = 0, again = 0; const all = Object.values(L.layers);
  setInterval(() => {
    for (const l of all) if (l.group) l.hi = 60; // the arms reach higher than they load
    const ready = all.filter(l => l.group).length; if (ready !== seen) { seen = ready; apply(); }
    const lost = all.filter(l => l.state === 'failed'); if (!lost.length || tries >= 4 || performance.now() < again) return;
    tries++; again = performance.now() + 700 * tries; for (const l of lost) l.state = 'idle';
    L.enter(Math.max([...document.querySelectorAll('[data-view]')].findIndex(x => x.classList.contains('on')), 0));
  }, 60);
  const v = JSON.parse((document.querySelector('[data-view].on') ?? document.querySelector('[data-view]')).dataset.view); long = v.show.includes('f2x');
  goal = POSES[v.pose ?? 'home'].slice(); from = goal.slice(); for (let i = 0; i < 6; i++) lead[i] = copy[i] = goal[i]; apart = apartFrom = apartTo = v.apart ?? 0; laid = v.laid ?? laid; apply(); besides(v);
  window.arms = { lead, copy, aim, size, apply };
}
