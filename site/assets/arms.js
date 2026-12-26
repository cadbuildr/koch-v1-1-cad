// Poses the two arms about the joint axes of the CAD model. The leader is moved, the follower copies it.
// Units: cm and degrees.
const L = window.landmark, calm = matchMedia('(prefers-reduced-motion: reduce)'), D = Math.PI / 180;
const { chain: CHAIN, tip: TIP, joints: JOINTS, poses: POSES } = JSON.parse(document.getElementById('arms').textContent);
// where each arm stands: a turn about Z, then a shift
const STAND = { f: [180, -14, 6], l: [-90, 14, 8.2] };
// how far each piece moves out when the arms come apart: up, forward, sideways
const OUT = { 0: [0, 0, 0], '0s': [3.2, 0, 0], 1: [6.6, 0, 0], '1s': [8.8, -5.5, 0], 2: [12, 0, 0], '2s': [15, 0, 0], 3: [15.5, 5, 0], '3s': [15.5, 8.5, 0], 4: [18.5, 11, 0], '4s': [13.5, 11, 0], 5: [9.5, 11, 0], '5s': [9.5, 11, 6], 6: [6.5, 6, 0] };
const lead = POSES.home.slice(), copy = lead.slice(); let goal = lead.slice(), from = lead.slice(), t0 = 0, span = 1, apart = 0, apartTo = 0, apartFrom = 0;
let long = false, running = false, last = 0, n = 0;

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
    // with the longer upper arm everything after the elbow is the same part, 4 cm further up
    const more = arm === 'f' && long && k > 2 ? 4 : 0;
    for (const s of ['', 's']) {
      const [up, f, side] = OUT[k + s] ?? OUT[k], name = arm + k + (arm === 'f' && k === 2 && long ? 'x' : '') + s;
      put(name, mul(m, shift((fwd[0] * f + fwd[1] * side) * apart, (fwd[1] * f + fwd[0] * side) * apart, up * apart + more)));
    }
    if (k === 5 && arm === 'f') { const p = mm(TIP); p[2] += more; report([0, 4, 8].map(i => m[i] * p[0] + m[i + 1] * p[1] + m[i + 2] * p[2] + m[i + 3]), [x, y - 1.2]); }
  }
}
const where = document.getElementById('where');
function report(p, axis) {
  if (!where) return; const r = Math.hypot(p[0] - axis[0], p[1] - axis[1]), z = p[2];
  where.textContent = z < 0 ? 'The fingertip would be below the table.' : `Fingertip: ${r.toFixed(0)} cm from the base axis, ${z.toFixed(0)} cm above the table.`;
}
const sliders = [...document.querySelectorAll('[data-joint]')];
function apply() {
  place('l', lead); place('f', copy);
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
  apply(); if (busy) run();
}
const run = () => { if (!running) { running = true; requestAnimationFrame(frame); } };
function aim(q, a = 0, ms = 1500) { from = lead.slice(); goal = q.slice(); apartFrom = apart; apartTo = a; t0 = last = performance.now(); span = ms; run(); }

// the longer upper arm stands in for the original one
function size(on) {
  if (on === long) return; long = on;
  document.querySelectorAll('[data-long]').forEach(b => b.setAttribute('aria-pressed', String((b.dataset.long === '1') === on)));
  for (const s of ['', 's']) { const a = L.layers['f2' + s], b = L.layers['f2x' + s]; a.goal = on ? 0 : 1; b.goal = on ? 1 : 0; }
  L.enterLayers?.(); if (on) for (const k of ['f2x', 'f2xs']) if (L.layers[k].state === 'idle') load(k);
  apply();
}
function load(k) { const b = document.querySelector(`[data-layer="${k}"]`); if (b) { b.checked = true; b.dispatchEvent(new Event('change')); } }

// on a wide screen the panel covers the left third: aim there, so that the arms stand beside it
function besides(v) { if (v.beside && innerWidth > 860) { [L.goal.x, L.goal.y, L.goal.z] = v.beside; L.goal.span = v.besideSpan; L.wake(); } }
if (L) {
  addEventListener('chapter', e => {
    const v = e.detail.view, on = v.show.includes('f2x'); long = on; document.querySelectorAll('[data-long]').forEach(b => b.setAttribute('aria-pressed', String((b.dataset.long === '1') === on)));
    aim(POSES[v.pose ?? 'home'], v.apart ?? 0);
    setTimeout(besides, 0, v);
  });
  sliders.forEach((e, i) => e.addEventListener('input', () => { goal = lead.slice(); goal[i] = +e.value; from = goal.slice(); apartFrom = apartTo = apart = 0; lead[i] = +e.value; last = performance.now(); run(); }));
  document.querySelectorAll('[data-pose]').forEach(b => b.addEventListener('click', () => aim(POSES[b.dataset.pose])));
  document.querySelectorAll('[data-long]').forEach(b => b.addEventListener('click', () => size(b.dataset.long === '1')));
  let seen = 0, tries = 0, again = 0; const all = Object.values(L.layers);
  setInterval(() => {
    for (const l of all) if (l.group) l.hi = 60; // the arms reach higher than they load
    const ready = all.filter(l => l.group).length; if (ready !== seen) { seen = ready; apply(); }
    const lost = all.filter(l => l.state === 'failed'); if (!lost.length || tries >= 4 || performance.now() < again) return;
    tries++; again = performance.now() + 700 * tries; for (const l of lost) l.state = 'idle';
    L.enter(Math.max([...document.querySelectorAll('[data-view]')].findIndex(x => x.classList.contains('on')), 0));
  }, 60);
  const v = JSON.parse((document.querySelector('[data-view].on') ?? document.querySelector('[data-view]')).dataset.view); long = v.show.includes('f2x');
  goal = POSES[v.pose ?? 'home'].slice(); from = goal.slice(); for (let i = 0; i < 6; i++) lead[i] = copy[i] = goal[i]; apart = apartFrom = apartTo = v.apart ?? 0; apply(); besides(v);
  window.arms = { lead, copy, aim, size, apply };
}
