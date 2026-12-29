// Helix 3D sim: the picture, the controller and the panels. All physics and all robot code run in Java (sim3d/src).
import * as T from './three.module.min.js';
const $ = id => document.getElementById(id), store = { get(k, d) { try { return JSON.parse(localStorage.getItem('hx.' + k)) ?? d; } catch { return d; } }, set(k, v) { try { localStorage.setItem('hx.' + k, JSON.stringify(v)); } catch { } } };

// ===================== connection =====================
let ws, info = {}, full = {}, states = [], seen = 0;
const send = (...a) => { if (ws && ws.readyState === 1) ws.send(a.join('\t')); };
function connect() {
  ws = new WebSocket(`ws://${location.host}/ws`); ws.binaryType = 'arraybuffer';
  ws.onmessage = e => {
    if (typeof e.data !== 'string') { const s = new Float32Array(e.data); if (states.length && s[0] < states[states.length - 1][0]) states = []; states.push(s); if (states.length > 12) states.shift(); seen = performance.now(); return; }
    const m = JSON.parse(e.data); if (m.reloading) { big('compiling...', 60000); return; } if (m.field) { build(); return; }
    info = m; if (m.robot) { full = m; menuFill(); } panels(); for (const k of m.ev || []) sound(k);
  };
  ws.onopen = () => { big(''); build(); send('speed', opt.speed); };
  ws.onclose = () => { big('sim not running', 1e9); setTimeout(connect, 700); };
}

// ===================== 3D scene =====================
const canvas = $('c'), ren = new T.WebGLRenderer({ canvas, antialias: true, powerPreference: 'high-performance' });
ren.shadowMap.enabled = true; ren.shadowMap.type = T.PCFSoftShadowMap; ren.outputColorSpace = T.SRGBColorSpace; ren.toneMapping = T.ACESFilmicToneMapping; ren.toneMappingExposure = 1.35;
const scene = new T.Scene(); scene.background = new T.Color(0x23272c); scene.fog = new T.Fog(0x23272c, 7, 16);
const cam = new T.PerspectiveCamera(52, 1, 0.05, 40); cam.up.set(0, 0, 1);
scene.add(new T.HemisphereLight(0xf6f8ff, 0x777069, 1.9));
const sun = new T.DirectionalLight(0xfff4e2, 2.1); sun.position.set(-1.6, -2.4, 5.5); sun.castShadow = true; sun.shadow.mapSize.set(2048, 2048); Object.assign(sun.shadow.camera, { left: -2.6, right: 2.6, top: 2.6, bottom: -2.6, near: 1, far: 10 }); sun.shadow.bias = -0.0006; sun.shadow.normalBias = 0.01; scene.add(sun);
const fill = new T.DirectionalLight(0xbfd2ff, 0.6); fill.position.set(3, 3, 3); scene.add(fill);
const mat = (c, r = 0.6, m = 0, o = {}) => new T.MeshStandardMaterial({ color: c, roughness: r, metalness: m, ...o });
const M = { steel: mat(0x868d95, 0.5, 0.15), alu: mat(0xc9ced3, 0.4, 0.2), frame: mat(0x9ba0a5, 0.45, 0.2), rail: mat(0x1c1e21, 0.6), hips: mat(0x57a03f, 0.35), top: mat(0xe2a23f, 0.5), bstop: mat(0x5b3a78, 0.5), redF: mat(0xd0282b, 0.45), blueF: mat(0x2436b8, 0.45), smoke: new T.MeshStandardMaterial({ color: 0x8f979e, roughness: 0.15, transparent: true, opacity: 0.34, side: T.DoubleSide, depthWrite: false }), black: mat(0x17191c, 0.75), rubber: mat(0x101113, 0.9), panel: mat(0xa9b0b6, 0.42, 0.1), white: mat(0xe9ebec, 0.6), motor: mat(0xe8c21a, 0.45), gear: mat(0x6e757d, 0.6), hub: mat(0x1c1d20, 0.6), orange: mat(0xe8702a, 0.6), green: mat(0x3a9a57, 0.55), clear: new T.MeshStandardMaterial({ color: 0xdfe9f2, roughness: 0.1, transparent: true, opacity: 0.17, side: T.DoubleSide, depthWrite: false }), red: mat(0xd63a3f, 0.5), blue: mat(0x2f6fe0, 0.5), led: new T.MeshBasicMaterial({ color: 0x45ff6a }) };
function tex(w, h, draw, rep) { const c = document.createElement('canvas'); c.width = w; c.height = h; draw(c.getContext('2d'), w, h); const t = new T.CanvasTexture(c); t.colorSpace = T.SRGBColorSpace; t.anisotropy = 8; if (rep) { t.wrapS = t.wrapT = T.RepeatWrapping; t.repeat.set(rep, rep); } return t; }
const mesh = (g, m, p, sh = true) => { const o = new T.Mesh(g, m); if (p) o.position.set(...p); o.castShadow = sh; o.receiveShadow = true; return o; };
const boxG = (x, y, z) => new T.BoxGeometry(x, y, z), cylY = (r, h, n = 24) => new T.CylinderGeometry(r, r, h, n), cylZ = (r, h, n = 24) => cylY(r, h, n).rotateX(Math.PI / 2), cylX = (r, h, n = 24) => cylY(r, h, n).rotateZ(Math.PI / 2);
const HALF = 1.8288;

// ---- things that never change: tiles, tape, walls ----
{
  const tile = tex(512, 512, (g, w) => { g.fillStyle = '#65696d'; g.fillRect(0, 0, w, w); for (let i = 0; i < 9000; i++) { const v = 84 + Math.random() * 40 | 0; g.fillStyle = `rgba(${v},${v + 3},${v + 6},.35)`; g.fillRect(Math.random() * w, Math.random() * w, 2, 2); }
    g.strokeStyle = '#46494d'; g.lineWidth = 3; for (const v of [0, 1]) { g.beginPath(); for (let i = 0; i <= 8; i++) { const a = i * 64, o = (i % 2 ? 9 : -9); v ? g.lineTo(a, 0 + o) : g.lineTo(0 + o, a); } g.stroke(); g.beginPath(); for (let i = 0; i <= 8; i++) { const a = i * 64, o = (i % 2 ? 9 : -9); v ? g.lineTo(a, w + o) : g.lineTo(w + o, a); } g.stroke(); } }, 6);
  const f = mesh(new T.PlaneGeometry(2 * HALF, 2 * HALF), new T.MeshStandardMaterial({ map: tile, roughness: 0.95 }), [0, 0, 0], false); scene.add(f);
  const g = mesh(new T.CircleGeometry(12, 48), mat(0x33373c, 0.95), [0, 0, -0.03], false); scene.add(g);
  const tape = (x0, x1, y0, y1, m) => scene.add(mesh(boxG(x1 - x0, y1 - y0, 0.001), m, [(x0 + x1) / 2, (y0 + y1) / 2, 0.001], false)), t = 0.0254;
  for (const s of [-1, 1]) { const m = s < 0 ? M.red : M.blue, q = (a, b, c, d) => s < 0 ? tape(a, b, c, d, m) : tape(-b, -a, -d, -c, m);
    q(-1.5493 - t, -1.5493, 0.6224, 1.2064, m); q(-HALF, -1.5493, 0.6224, 0.6224 + t); q(-HALF, -1.5493, 1.2064 - t, 1.2064); q(-HALF, -1.2448, -HALF, -1.7778);           // LOADING ZONE, GARDEN
    for (const y of [-1.23, 1.23]) scene.add(mesh(boxG(1.37, 0.05, 0.002), m, [s * (HALF + 0.12 + 0.685), y, -0.028], false)); scene.add(mesh(boxG(0.05, 2.5, 0.002), m, [s * (HALF + 1.49), 0, -0.028], false)); }
  for (const [x, y, a, b] of [[HALF + .012, 0, .02, 3.7], [-HALF - .012, 0, .02, 3.7], [0, HALF + .012, 3.7, .02], [0, -HALF - .012, 3.7, .02]]) {
    const w = mesh(boxG(a, b, 0.27), M.clear, [x, y, 0.15], false); w.receiveShadow = false; scene.add(w); scene.add(mesh(boxG(a + .012, b + .012, 0.026), M.rail, [x, y, 0.294])); scene.add(mesh(boxG(a + .012, b + .012, 0.03), M.rail, [x, y, 0.012]));
    for (let i = -3; i <= 3; i++) scene.add(mesh(boxG(.024, .024, .29), M.rail, [x + (a > b ? i * .609 : 0), y + (b > a ? i * .609 : 0), .148])); }
}
// ---- balls: a skin with holes, so you see them roll ----
const holes = c => tex(512, 256, (g, w, h) => { g.fillStyle = c; g.fillRect(0, 0, w, h); g.fillStyle = 'rgba(12,10,6,.72)'; for (const [v, n, o] of [[.12, 4, 0], [.31, 8, .5], [.5, 9, 0], [.69, 8, .5], [.88, 4, 0]]) for (let i = 0; i < n; i++) { const s = Math.sin(v * Math.PI); g.beginPath(); for (const d of [-w, 0, w]) g.ellipse((i + o) / n * w + d, v * h, 13 / s, 13, 0, 0, 7); g.fill(); } });
const ballG = new T.SphereGeometry(1, 28, 18); const kinds = [['#f3c21c', 40, 0.0355, 0], ['#d2353b', 8, 0.0455, 40], ['#2c69dc', 8, 0.0455, 48]].map(([c, n, r, from]) => { const m = new T.InstancedMesh(ballG, new T.MeshStandardMaterial({ map: holes(c), roughness: 0.5 }), n); m.castShadow = m.receiveShadow = true; m.frustumCulled = false; scene.add(m); return { m, n, r, from }; });

// ---- field + robot, from the sizes the physics uses ----
let hives = [], bot, turret, roller, flyw, wheels = [], dyn = new T.Group(), D = null; scene.add(dyn);
async function build() {
  const f = await (await fetch('field.json')).json(); D = f; for (const o of [...dyn.children]) { dyn.remove(o); o.traverse(q => q.geometry && q.geometry.dispose()); } hives = []; wheels = [];
  const [px, pz] = f.pivot; for (let h = 0; h < 2; h++) { const g = new T.Group(); g.position.set(h ? px : -px, 0, pz); hives.push(g); dyn.add(g); cells(g, h, f.cell); }
  for (const b of f.boxes) { if (['wall', 'cell', 'flower'].includes(b.k) || b.f === 2 || b.n === 'arm') continue; const m = mesh(boxG(b.h[0] * 2, b.h[1] * 2, b.h[2] * 2), b.k === 'sign' ? signM : M[b.k] || M.steel); const q = new T.Matrix4().makeBasis(new T.Vector3(...b.u), new T.Vector3(...b.v), new T.Vector3(...b.w)); m.quaternion.setFromRotationMatrix(q); m.position.set(...b.c); (b.f >= 0 ? hives[b.f] : dyn).add(m); }
  for (const q of f.flowers) flower(...q);
  robot(f.robot);
}
const signM = new T.MeshStandardMaterial({ roughness: .6, map: tex(660, 180, (g, w, h) => { g.fillStyle = '#efe08a'; g.fillRect(0, 0, w, h); for (const x0 of [0, w - 96]) for (let i = 0; i < 4; i++) for (let k = 0; k < 5; k++) { const x = x0 + 12 + i * 27, y = 4 + k * 32 + (i % 2) * 16; g.beginPath(); for (let a = 0; a < 6; a++) g.lineTo(x + 17 * Math.cos(a * 1.0472), y + 17 * Math.sin(a * 1.0472)); g.closePath(); g.fillStyle = (i + k) % 3 ? '#f3bf22' : '#c98f10'; g.fill(); g.strokeStyle = '#4a3a08'; g.lineWidth = 3; g.stroke(); } }) });
// AprilTags 30-45 of the family tag36h11 (AprilRobotics/apriltag, BSD-2-Clause, (C) 2013-2016 The Regents of The University of Michigan)
const TAGS = [0xe2cfda160, 0x2ff497c63, 0x47240671b, 0x5047a2e55, 0x635ca87c7, 0x691254166, 0x68f43d94a, 0x6ef24bdb6, 0x8cdd8f886, 0x9de96b718, 0xaff6e5a8a, 0xbae46f029, 0xd225b6d59, 0xdf8ba8c01, 0xe3744a22f, 0xfbb59375d],
  BX = [1, 2, 3, 4, 5, 2, 3, 4, 3, 6, 6, 6, 6, 6, 5, 5, 5, 4, 6, 5, 4, 3, 2, 5, 4, 3, 4, 1, 1, 1, 1, 1, 2, 2, 2, 3], BY = [1, 1, 1, 1, 1, 2, 2, 2, 3, 1, 2, 3, 4, 5, 2, 3, 4, 3, 6, 6, 6, 6, 6, 5, 5, 5, 4, 6, 5, 4, 3, 2, 5, 4, 3, 4], tagMats = {};
const tagM = id => tagMats[id] ??= (() => { const t = tex(160, 160, g => { g.fillStyle = '#fff'; g.fillRect(0, 0, 160, 160); g.fillStyle = '#0c0c0c'; g.fillRect(16, 16, 128, 128); g.fillStyle = '#fff'; for (let i = 0; i < 36; i++) if (Math.floor(TAGS[id - 30] / 2 ** (35 - i)) % 2) g.fillRect((BX[i] + 1) * 16, (BY[i] + 1) * 16, 16, 16); }); t.magFilter = T.NearestFilter; return new T.MeshStandardMaterial({ map: t, roughness: .8 }); })();
function rounded(pts, r, P = T.Shape) { const s = new P(), n = pts.length, at = (p, q, d) => { const l = Math.hypot(q[0] - p[0], q[1] - p[1]); return [p[0] + (q[0] - p[0]) * d / l, p[1] + (q[1] - p[1]) * d / l]; }; pts.forEach((p, i) => { const a = at(p, pts[(i + n - 1) % n], r), b = at(p, pts[(i + 1) % n], r); i ? s.lineTo(...a) : s.moveTo(...a); s.quadraticCurveTo(p[0], p[1], ...b); }); s.closePath(); return s; }
// CELL: two colored frames, thin clear panels between them, tags on the bottom (manual figures 9-9 to 9-11)
function cells(g, h, [a0, a1, hw, fl, wall, peak]) {
  const F = h ? M.blueF : M.redF, w = .02, o = [[-hw, fl], [hw, fl], [hw, fl + wall], [0, fl + peak], [-hw, fl + wall]], big = [[-hw - w, fl - .012], [hw + w, fl - .012], [hw + w, fl + wall + w * .55], [0, fl + peak + w * 1.2], [-hw - w, fl + wall + w * .55]];
  const ring = rounded(big, .045), hole = rounded([...o].reverse(), .028, T.Path); ring.holes.push(hole); const fg = new T.ExtrudeGeometry(ring, { depth: .014, bevelEnabled: false, curveSegments: 6 }).rotateX(Math.PI / 2), ear = new T.ExtrudeGeometry(rounded([[-.1, fl - .008], [-.022, fl - .05], [.022, fl - .05], [.1, fl - .008]], .006), { depth: .014, bevelEnabled: false }).rotateX(Math.PI / 2);
  for (const s of [-1, 1]) {
    for (const y of [a0 + .007, a1 - .007]) for (const G of [fg, ear]) g.add(mesh(G, F, [0, s * y + .007, 0]));
    const quad = (p, q, m) => { const v = new Float32Array([p[0], s * a0, p[1], q[0], s * a0, q[1], q[0], s * a1, q[1], p[0], s * a0, p[1], q[0], s * a1, q[1], p[0], s * a1, p[1]]), ge = new T.BufferGeometry(); ge.setAttribute('position', new T.BufferAttribute(v, 3)); ge.computeVertexNormals(); const k = mesh(ge, m, null, false); k.receiveShadow = false; k.renderOrder = 2; g.add(k); };
    for (let i = 0; i < 5; i++) quad(o[i], o[(i + 1) % 5], i === 2 || i === 3 ? M.smoke : M.clear);
    const back = mesh(new T.ShapeGeometry(rounded(o, .028)), M.clear, [0, s * a0, 0], false); back.rotation.x = Math.PI / 2; back.renderOrder = 2; g.add(back);
    g.add(mesh(boxG(.46, .125, .004), M.white, [0, s * .3626, -.0535])); const off = [-.1651, -.06985, .06985, .1651], id = h ? (s < 0 ? 38 : 42) : (s < 0 ? 34 : 30);
    for (let i = 0; i < 4; i++) { const m = mesh(new T.PlaneGeometry(.1032, .1032), tagM(id + i), [-s * off[i], s * .3626, -.0563], false); m.rotation.set(Math.PI, 0, s < 0 ? 0 : Math.PI); g.add(m); }
    // arm: square tube, bent plates up to the pivot, damper
    g.add(mesh(boxG(.026, a1 - .10, .026), M.frame, [0, s * (a1 + .10) / 2, fl - .027])); const pl = mesh(boxG(.034, .135, .034), M.frame, [0, s * .056, -.03]); pl.rotation.x = -s * .52; g.add(pl); const d = mesh(cylY(.008, .05, 10), M.black, [0, s * .105, -.028]); d.rotation.x = s * .6; g.add(d);
  }
  g.add(mesh(cylX(.02, .07), M.black)); g.add(mesh(boxG(.012, .07, .09), M.black, [h ? -.045 : .045, 0, -.02]));
}
// FLOWER: 4 green pipes, orange top plate, black middle and bottom plates, silver posts and the purple backstop at the wall side (manual figure 9-12)
function flower(x, y, yaw) {
  const g = new T.Group(); g.position.set(x, y, 0); g.rotation.z = yaw; dyn.add(g); const o = [[.061, -.045], [.061, .045], [.046, .058], [0, .0745], [-.046, .058], [-.061, .045], [-.061, -.045], [-.046, -.058], [0, -.0745], [.046, -.058]];
  const plate = (r, z, t, m) => { const s = rounded(o, .006), c = new T.Path(); c.absarc(0, 0, r, 0, Math.PI * 2, true); s.holes.push(c); g.add(mesh(new T.ExtrudeGeometry(s, { depth: t, bevelEnabled: false, curveSegments: 28 }), m, [0, 0, z])); };
  plate(.0355, 0, .011, M.rail); plate(.044, .101, .0075, M.rail); plate(.05075, .537, .009, M.top);
  for (const a of [-1, 1]) for (const b of [-1, 1]) { const px = a * .0438, py = b * .047; g.add(mesh(cylZ(.013, .43, 20), M.hips, [px, py, .324])); g.add(mesh(cylZ(.0168, .028, 20), M.rail, [px, py, .1215])); const c = mesh(new T.CylinderGeometry(.0172, .0158, .024, 20).rotateX(Math.PI / 2), M.top, [px, py, .526]); g.add(c); }
  for (const b of [-1, 1]) { g.add(mesh(boxG(.0254, .0254, .09), M.alu, [-.046, b * .031, .056])); g.add(mesh(cylZ(.004, .026, 10), M.white, [-.0157, b * .0625, .558])); const q = mesh(boxG(.012, .062, .007), M.bstop, [-.035, b * .0443, .5745]); q.rotation.z = -b * .81; g.add(q); g.add(mesh(cylZ(.006, .009, 12), M.bstop, [-.0157, b * .0625, .5745])); }
  g.add(mesh(boxG(.012, .056, .007), M.bstop, [-.054, 0, .5745])); g.add(mesh(boxG(.03, .05, .02), M.rail, [-.076, 0, .105]));
}
function robot([track, base, wd, rX, rZ, rR, rW, piv, exH, camH, camP, shotA, len, wid, rear, exF]) {
  bot = new T.Group(); dyn.add(bot); const x0 = -rear, x1 = len - rear, r = wd / 2, mw = track / 2 - .05;
  // side modules: two plates, a grip wheel at the rear, an omni at the front, the motor between them
  const plate = h => { const s = new T.Shape(), c = .045; s.moveTo(x0 + c, .012); s.lineTo(x1 - c, .012); s.quadraticCurveTo(x1, .012, x1, .012 + c); s.lineTo(x1, .11); s.lineTo(x1 - .09, h); s.lineTo(x0 + .03, h); s.quadraticCurveTo(x0, h, x0, h - .03); s.lineTo(x0, .012 + c); s.quadraticCurveTo(x0, .012, x0 + c, .012); return new T.ExtrudeGeometry(s, { depth: .004, bevelEnabled: false }).rotateX(Math.PI / 2); };
  for (const s of [-1, 1]) {
    bot.add(mesh(plate(.205), M.panel, [0, s > 0 ? wid / 2 : -wid / 2 + .004, 0])); bot.add(mesh(plate(.175), M.panel, [0, s > 0 ? mw + .004 : -mw, 0]));
    const g = new T.Group(); g.position.set(0, s * track / 2, r); g.add(mesh(cylY(r, .026, 30), M.rubber)); g.add(mesh(cylY(r * .72, .028, 24), M.black)); for (let i = 0; i < 5; i++) { const a = i * 1.2566; g.add(mesh(cylY(.009, .03, 10), M.panel, [Math.cos(a) * .026, 0, Math.sin(a) * .026])); } bot.add(g);
    const o = new T.Group(); o.position.set(base, s * track / 2, r); o.add(mesh(cylY(r * .8, .022, 24), M.white)); for (let i = 0; i < 12; i++) { const a = i * Math.PI / 6, q = mesh(new T.CapsuleGeometry(.0085, .012, 3, 8), M.rubber, [Math.cos(a) * (r - .0085), i % 2 ? .006 : -.006, Math.sin(a) * (r - .0085)]); q.rotation.y = -a; q.rotation.order = 'YXZ'; q.rotation.x = Math.PI / 2; o.add(q); } bot.add(o); wheels.push([g, o, s]);
    bot.add(mesh(cylX(.018, .09), M.motor, [.13, s * (track / 2 + .004), .075])); bot.add(mesh(cylX(.0185, .05), M.black, [.195, s * (track / 2 + .004), .075]));
    bot.add(mesh(boxG(.03, wid / 2 - mw, .008), M.white, [.02, s * (mw + wid / 2) / 2, .206]));
  }
  // goBILDA channels, hubs, battery
  const ch = tex(256, 64, (g, w, h) => { g.fillStyle = '#c6cacd'; g.fillRect(0, 0, w, h); g.fillStyle = '#5b6066'; for (let i = 0; i < 4; i++) { g.beginPath(); g.arc(32 + i * 64, 32, 13, 0, 7); g.fill(); for (let k = 0; k < 8; k++) { g.beginPath(); g.arc(32 + i * 64 + Math.cos(k * .785) * 24, 32 + Math.sin(k * .785) * 24, 3.4, 0, 7); g.fill(); } } }), chM = new T.MeshStandardMaterial({ map: ch, roughness: .45, metalness: .15 });
  bot.add(mesh(boxG(.048, 2 * mw, .048), chM, [-.02, 0, .064])); bot.add(mesh(boxG(.048, 2 * mw, .048), chM, [-.02, 0, .112])); bot.add(mesh(boxG(.05, 2 * mw + .03, .022), chM, [rX + .012, 0, .178])); bot.add(mesh(cylY(.018, .11), M.motor, [rX + .012, -.02, .207])); bot.add(mesh(cylY(.0185, .04), M.black, [rX + .012, .055, .207]));
  for (const s of [-1, 1]) { const hub = mesh(boxG(.10, .028, .13), M.hub, [.16, s * (mw - .02), .125]); bot.add(hub); bot.add(mesh(boxG(.03, .03, .132), M.orange, [.16, s * (mw - .02), .125])); }
  bot.add(mesh(boxG(.14, .045, .03), M.orange, [.06, .1, .04]));
  // elastic roller
  roller = new T.Group(); roller.position.set(rX, 0, rZ); bot.add(roller); for (const s of [-1, 1]) { roller.add(mesh(cylY(rR, .006, 30), M.gear, [0, s * rW / 2, 0])); } roller.add(mesh(cylY(.004, rW + .05, 6), M.alu)); const el = new T.LineBasicMaterial({ color: 0xd9b872 }), pts = []; for (let i = 0; i < 22; i++) { const a = i / 22 * 6.283; pts.push(Math.cos(a) * rR, -rW / 2, Math.sin(a) * rR, Math.cos(a) * rR, rW / 2, Math.sin(a) * rR); } const lg = new T.BufferGeometry(); lg.setAttribute('position', new T.Float32BufferAttribute(pts, 3)); roller.add(new T.LineSegments(lg, el));
  // turret: ring gear, plates, flywheel, curved hood, Limelight
  bot.add(mesh(boxG(.05, 2 * mw, .012), M.alu, [piv, 0, .218])); turret = new T.Group(); turret.position.set(piv, 0, 0); bot.add(turret);
  const teeth = new T.Shape(); for (let i = 0; i < 120; i++) { const a = i / 120 * 6.283, q = i % 2 ? .098 : .093; i ? teeth.lineTo(Math.cos(a) * q, Math.sin(a) * q) : teeth.moveTo(q, 0); } const hole = new T.Path(); hole.absarc(0, 0, .066, 0, 7); teeth.holes.push(hole); turret.add(mesh(new T.ExtrudeGeometry(teeth, { depth: .014, bevelEnabled: false }), M.gear, [0, 0, .232]));
  for (const s of [-1, 1]) turret.add(mesh(boxG(.12, .004, .15), M.panel, [0, s * .052, .322])); flyw = new T.Group(); flyw.position.set(-.022, 0, .325); turret.add(flyw); flyw.add(mesh(cylY(.046, .03, 28), M.green)); for (let i = 0; i < 3; i++) flyw.add(mesh(boxG(.085, .032, .006), M.black, [0, 0, 0])).children.at(-1).rotation.y = i * 1.047;
  for (const s of [-1, 1]) turret.add(mesh(cylY(.018, .05), M.motor, [-.022, s * .08, .325]));
  const hood = new T.CylinderGeometry(.122, .122, .09, 20, 1, true, 0, 1.25); const hm = mesh(hood, new T.MeshStandardMaterial({ color: 0x30343a, roughness: .5, side: T.DoubleSide }), [-.022, 0, .325]); hm.rotation.y = -Math.PI / 2 - (shotA - 60) * Math.PI / 180 - .15; turret.add(hm);
  const lime = new T.Group(); lime.position.set(D.robot[7] * 0 + .062, 0, camH); lime.rotation.y = -camP * Math.PI / 180; lime.add(mesh(boxG(.022, .078, .05), M.black)); lime.add(mesh(cylX(.008, .01), M.gear, [.013, 0, 0])); for (const s of [-1, 1]) lime.add(mesh(cylX(.007, .002), M.led, [.012, s * .024, 0], false)); turret.add(lime);
}

// ---- shot trails ----
const TN = 1500, tp = new Float32Array(TN * 6), tc = new Float32Array(TN * 6), age = new Float32Array(TN).fill(9), tg = new T.BufferGeometry(); let ti = 0; tg.setAttribute('position', new T.BufferAttribute(tp, 3)); tg.setAttribute('color', new T.BufferAttribute(tc, 3));
const trail = new T.LineSegments(tg, new T.LineBasicMaterial({ vertexColors: true, transparent: true, blending: T.AdditiveBlending, depthWrite: false })); trail.frustumCulled = false; scene.add(trail); const prev = new Map();

// ===================== cameras =====================
const CAMS = ['Driver', 'Chase', 'Top', 'Orbit', 'Turret']; const opt = { cam: store.get('cam', 0), seat: store.get('seat', 0), sound: store.get('sound', true), trail: store.get('trail', true), q: store.get('q', 0), speed: 1, mode: store.get('mode', 'free'), eye: store.get('eye', 1.65) };
const look = new T.Vector3(0, 0, 0.3), orb = { a: -2.2, e: 0.6, d: 4.2 }; let drag = null;
canvas.addEventListener('pointerdown', e => { drag = [e.clientX, e.clientY]; canvas.setPointerCapture(e.pointerId); }); canvas.addEventListener('pointerup', () => drag = null);
canvas.addEventListener('pointermove', e => { if (!drag) return; orb.a -= (e.clientX - drag[0]) * .006; orb.e = Math.max(.05, Math.min(1.5, orb.e + (e.clientY - drag[1]) * .006)); drag = [e.clientX, e.clientY]; if (opt.cam !== 3) { opt.cam = 3; $('camb').textContent = 'Camera: Orbit'; } }); canvas.addEventListener('wheel', e => { orb.d = Math.max(1, Math.min(9, orb.d * (1 + e.deltaY * .001))); }, { passive: true });
function view(x, y, h, ta, dt) {
  if (window.hx.lookAt) { const [e, t, f] = window.hx.lookAt; cam.up.set(0, 0, 1); cam.position.set(...e); cam.lookAt(...t); cam.fov = f; cam.updateProjectionMatrix(); return; }   // tests
  const s = full.blue ? 1 : -1, k = 1 - Math.exp(-dt * 7); let fov = 52;
  if (opt.cam === 0) { cam.position.set(s * (HALF + 0.85), -s * opt.seat * 0.9, opt.eye); const near = Math.max(0, Math.min(1, (s * x + .2) / 1.6)); look.lerp(new T.Vector3(x * .35 - s * .15 + s * near * .35, y * .45, .80 - near * .5), k); fov = 64; }
  else if (opt.cam === 1) { const b = new T.Vector3(x - 1.25 * Math.cos(h), y - 1.25 * Math.sin(h), 1.0); cam.position.lerp(b, k); look.lerp(new T.Vector3(x + .7 * Math.cos(h), y + .7 * Math.sin(h), .25), k); fov = 62; }
  else if (opt.cam === 2) { cam.position.set(s * .001, 0, 5.1); look.set(0, 0, 0); fov = 44; }
  else if (opt.cam === 3) { cam.position.set(orb.d * Math.cos(orb.a) * Math.cos(orb.e), orb.d * Math.sin(orb.a) * Math.cos(orb.e), .3 + orb.d * Math.sin(orb.e)); look.set(0, 0, .5); }
  else { const a = h + ta, p = D.robot[7], X = x + p * Math.cos(h) + .09 * Math.cos(a), Y = y + p * Math.sin(h) + .09 * Math.sin(a), e = D.robot[10] * Math.PI / 180; cam.position.set(X, Y, D.robot[9] + .015); look.set(X + Math.cos(a) * Math.cos(e), Y + Math.sin(a) * Math.cos(e), D.robot[9] + Math.sin(e)); fov = 42; }
  cam.up.set(opt.cam === 2 ? -s : 0, 0, opt.cam === 2 ? 0 : 1); cam.lookAt(look); if (cam.fov !== fov) { cam.fov = fov; cam.updateProjectionMatrix(); }
}

// ===================== picture loop =====================
const QUAL = [[1.5, 2048], [1, 1024], [1, 0], [0.75, 0]]; let lv = Math.min(opt.q, 3), slow = 0, W = 0, H = 0;
function quality() { const [r, s] = QUAL[lv]; ren.setPixelRatio(Math.min(devicePixelRatio, r)); sun.castShadow = s > 0; if (s && sun.shadow.mapSize.x !== s) { sun.shadow.mapSize.set(s, s); sun.shadow.map?.dispose(); sun.shadow.map = null; } W = 0; }
quality(); const m4 = new T.Matrix4(), q1 = new T.Quaternion(), q2 = new T.Quaternion(), v1 = new T.Vector3(), v2 = new T.Vector3(), sc = new T.Vector3(); let rt = 0, lastT = performance.now(), fps = 60; const wrap = a => Math.atan2(Math.sin(a), Math.cos(a));
function frame(now) {
  requestAnimationFrame(frame); draw(now);
}
function draw(now) {
  const dt = Math.min(.1, (now - lastT) / 1000); lastT = now; fps += ((dt ? 1 / dt : 60) - fps) * .05; if (document.visibilityState === 'visible' && dt < .09) { slow = fps < 45 ? slow + dt : Math.max(0, slow - dt); if (slow > 3 && lv < 3) { lv++; slow = 0; store.set('q', lv); quality(); } }
  if (innerWidth !== W || innerHeight !== H) { W = innerWidth; H = innerHeight; ren.setSize(W, H, false); cam.aspect = W / H; cam.updateProjectionMatrix(); }
  keysToPad(dt); if (!states.length || !D || !bot) return;
  // 12 ms behind the newest state, between the two states around that time: smooth, and almost no delay
  const L = states[states.length - 1]; rt += dt * opt.speed; const goal = L[0] - .012 * opt.speed; if (Math.abs(goal - rt) > .08) rt = goal; else rt += (goal - rt) * Math.min(1, dt * 5);
  let i = states.length - 1; while (i > 0 && states[i - 1][0] >= rt) i--; const b = states[i], a = states[Math.max(0, i - 1)], u = b[0] > a[0] ? Math.max(0, Math.min(1, (rt - a[0]) / (b[0] - a[0]))) : 1, mix = k => a[k] + (b[k] - a[k]) * u, ang = k => a[k] + wrap(b[k] - a[k]) * u;
  hives[0].rotation.x = mix(3); hives[1].rotation.x = mix(4); const x = mix(5), y = mix(6), h = ang(7), ta = ang(8);
  bot.position.set(x, y, 0); bot.rotation.z = h; turret.rotation.z = ta; roller.rotation.y = mix(10); flyw.rotation.y = -mix(11); for (const [g, o, s] of wheels) g.rotation.y = o.rotation.y = mix(s > 0 ? 12 : 13);
  for (const K of kinds) { for (let n = 0; n < K.n; n++) { const o = 24 + (K.from + n) * 8; v1.set(a[o], a[o + 1], a[o + 2]); v2.set(b[o], b[o + 1], b[o + 2]); const far = v1.distanceToSquared(v2) > .09; v1.lerp(v2, far ? 1 : u); q1.set(a[o + 3], a[o + 4], a[o + 5], a[o + 6]); q2.set(b[o + 3], b[o + 4], b[o + 5], b[o + 6]); q1.slerp(q2, u); m4.compose(v1, q1, sc.setScalar(K.r)); K.m.setMatrixAt(n, m4); if (opt.trail) trails(K.from + n, v1, b[o + 7], dt, K.from); } K.m.instanceMatrix.needsUpdate = true; }
  for (let k = 0; k < TN; k++) if (age[k] < 2) { age[k] += dt; const f = Math.max(0, 1 - age[k] / 1.6) * .8; for (let e = 0; e < 2; e++) { tc[k * 6 + e * 3] = f; tc[k * 6 + e * 3 + 1] = f * .85; tc[k * 6 + e * 3 + 2] = f * .45; } } tg.attributes.position.needsUpdate = tg.attributes.color.needsUpdate = true; trail.visible = opt.trail;
  view(x, y, h, ta, dt); ren.render(scene, cam); hud(L); hum(L);
}
function trails(id, p, st, dt) { const o = prev.get(id), fast = st === 0 && p.z > .4 && o && dt > 0; if (fast) { const d = Math.hypot(p.x - o[0], p.y - o[1], p.z - o[2]); if (d / dt > 1.6 && d < .4) { tp.set([o[0], o[1], o[2], p.x, p.y, p.z], ti * 6); age[ti] = 0; ti = (ti + 1) % TN; } } prev.set(id, [p.x, p.y, p.z]); }

// ===================== panels =====================
const mmss = s => { s = Math.ceil(s - 1e-3); return `${Math.floor(s / 60)}:${String(s % 60).padStart(2, '0')}`; }, PH = ['ready', 'AUTO', 'change over', 'TELEOP', 'finished', 'free practice']; let bigT = 0, lastBeep = 99;
function big(t, ms = 900) { $('big').textContent = t; bigT = t ? performance.now() + ms : 0; }
function put(id, t) { const e = $(id); if (e.textContent !== t) e.textContent = t; }
let runStart = 0; function hud(s) {
  const ph = s[1], wait = s[20]; if (bigT && performance.now() > bigT) big(''); if (s[21] && $('menu').hidden) big('paused', 200);
  put('time', ph === 5 ? mmssUp(Math.max(0, -wait)) : ph === 0 ? '--:--' : mmss(s[2])); put('phase', wait > 0 && ph ? 'get ready' : PH[ph] || '');
  if (wait > 0 && ph && ph !== 4) big(wait > .75 ? 'ready' : 'set', 150); else if (wait > -.6 && (ph === 1 || ph === 3 || ph === 5)) big('GO', 120);
  if (ph === 3 && s[2] < 10 && s[2] > 0) { const n = Math.ceil(s[2]); if (n !== lastBeep) { lastBeep = n; tone(660, .07, .12); } } else lastBeep = 99;
  const p = $('pips'); if (p.children.length !== 4) p.innerHTML = '<i></i><i></i><i></i><i></i>'; for (let i = 0; i < 4; i++) p.children[i].className = i < s[18] ? 'on' : ''; $('fly').style.width = Math.min(100, s[9] / 21) + '%'; put('flyn', s[9].toFixed(0)); put('bat', s[14].toFixed(1) + ' V'); $('bat').className = s[14] < 10 ? 'warn' : '';
}
const mmssUp = s => `${Math.floor(s / 60)}:${String(Math.floor(s % 60)).padStart(2, '0')}`;
function rowsTo(box, list, make) { while (box.children.length > list.length) box.lastChild.remove(); list.forEach((v, i) => { let e = box.children[i]; if (!e) box.append(e = make()); const c = e.children; for (let k = 0; k < v.length; k++) if (c[k].textContent !== v[k]) c[k].textContent = v[k]; }); }
function panels() {
  const m = info; document.body.classList.toggle('blue', !!full.blue); put('pts', String(m.score[0])); put('tips', String(m.tips)); put('opn', m.op || 'no OpMode'); put('err', m.error ? 'Your code crashed:\n' + m.error : '');
  rowsTo($('lines'), (m.tele || []).map(l => { const i = l.indexOf(' : '); return i < 0 ? ['', l] : [l.slice(0, i), l.slice(i + 3)]; }), () => { const d = document.createElement('div'); d.append(document.createElement('b'), document.createElement('span')); return d; });
  for (const d of $('lines').children) d.children[1].className = d.children[0].textContent === 'SHOOT' ? 'hot' : '';
  const T0 = m.tipT || [], gap = T0.length ? (T0[T0.length - 1] / T0.length).toFixed(1) + ' s' : '-', s = m.score;
  rowsTo($('rows'), [['Shots in', m.shots ? `${m.hits} of ${m.shots}, ${Math.round(100 * m.hits / m.shots)} %` : '-'], ['In our raised CELL', String(m.cell)], ['Time per tip', gap], ['Balls taken', String(m.picked)], ['Low / high / side', `${m.miss[0]} / ${m.miss[1]} / ${m.miss[2]}`], ['Bounced out', String(m.miss[4])], ['Points: tips', String(s[1])], ['CELL, FLOWER, GARDEN', String(s[2] + s[3] + s[4])], ['PARK + LEAVE', String(s[5] + s[6])]], () => { const r = document.createElement('tr'); r.append(document.createElement('td'), document.createElement('td')); return r; });
  put('last', m.last ? 'Last shot: ' + m.last : 'Our open CELL: ' + (m.up < 0 ? 'audience side' : 'far side')); $('last').className = m.last ? (m.last.startsWith('IN') ? 'in' : 'miss') : '';
}

// ===================== menu =====================
const NUMS = [['DRIVE_T', 'Seconds for 4 tiles, from a stop, full stick', 'Too fast in the sim? Make this bigger. Film the real robot: from the first move to 4 tiles further (2.44 m).'], ['TURN_T', 'Seconds for 5 turns on the spot, full stick', 'Turns too fast? Make this bigger.'], ['REAL_FAULTS', 'Troubles of the real robot (1 = yes, 0 = perfect sensors)', 'Pot gear slip, pot spikes, wrong Pinpoint poses, wrong pictures: as in the 21 Dec logs. Practice with 1.'], ['ODO_FREEZE_MIN', 'Pinpoint freezes about every ... minutes (0 = never)', 'Then the turret loses the CELL. The Driver Station says ODOMETRY FROZEN. Touchpad = fixed spot, or start the OpMode again.'], ['SHOT_HOME_CM', 'Distance of a perfect shot, cm', 'Flywheel at the fixed speed. Move the robot until balls go in the middle. Measure turret pivot to the CELL tags, on the floor.'], ['SHOT_ANGLE', 'Angle of the shot, degrees', 'Film one shot from the side. Measure the angle just after the ball leaves.'], ['SCATTER_DEG', 'Shot scatter, degrees', 'Raise it until the sim misses as often as the real robot from the same place.'], ['MASS', 'Robot mass, kg', 'With battery, on a scale.'], ['CG_X', 'Balance point, m ahead of the rear axle', 'Lay the robot on a pipe, move it until it balances.'], ['FEED_S', 'Seconds stagiu needs per ball', 'Hold L2 + L1 with 4 balls, film it.'], ['FLOWER_INTAKE', 'Intake pulls POLLEN out of a FLOWER (1 = yes)', ''], ['TAKES_NECTAR', 'Robot can take NECTAR (1 = yes)', '']];
const seg = (id, get, set) => { for (const b of $(id).children) b.onclick = () => { set(b.dataset.v); paint(); }; return () => { for (const b of $(id).children) b.setAttribute('aria-pressed', String(b.dataset.v === String(get()))); }; };
const paints = [seg('mode', () => opt.mode, v => { opt.mode = v; store.set('mode', v); }), seg('ally', () => full.blue ? 'blue' : 'red', v => { full.blue = v === 'blue'; swap(); side(); }), seg('spot', () => full.far ? 'far' : 'near', v => { full.far = v === 'far'; side(); }), seg('speed', () => opt.speed, v => { opt.speed = +v; send('speed', v); })];
const paint = () => { for (const p of paints) p(); $('autoBox').hidden = opt.mode !== 'match'; document.body.classList.toggle('blue', !!full.blue); }, side = () => send('side', full.blue ? 'blue' : 'red', full.far ? 'far' : 'near');
function swap() { for (const id of ['selT', 'selA']) { const a = full.blue ? /red/i : /blue/i, b = full.blue ? 'blue' : 'red', v = $(id).value, w = v.replace(a, b).toLowerCase(), o = [...$(id).options].find(q => q.value.toLowerCase() === w); if (o) $(id).value = o.value; } }
function options(id, list, cur, none) { const s = $(id), have = [...s.options].map(o => o.value).join(); if (have !== (none ? ',' : '') + list.join()) { s.textContent = ''; if (none) s.append(new Option(none, '')); for (const n of list) s.append(new Option(n, n)); } if (cur && list.includes(cur)) s.value = cur; }
function menuFill() {
  options('selT', full.teleops, full.selT); options('selA', full.autos, full.selA, 'No auto (stand still)'); $('table').checked = !!full.table; put('shot', 'Shot in the sim: ' + full.shot); put('drive', 'Drive in the sim: ' + full.drive + (full.fit ? ' · ' + full.fit : '')); put('prob', full.problem || ''); put('code', full.code ? ' (' + full.code + ')' : '');
  const n = $('nums'); if (!n.children.length) for (const [k, t, how] of NUMS) { const l = document.createElement('label'); l.className = 'row'; const s = document.createElement('span'), i = document.createElement('input'), d = document.createElement('small'); s.textContent = t; d.textContent = how; i.type = 'number'; i.step = 'any'; i.id = 'n_' + k; i.onchange = () => { if (i.value !== '' && isFinite(+i.value)) send('set', k, +i.value); }; l.append(s, i); if (how) l.append(d); n.append(l); }
  for (const [k] of NUMS) if (document.activeElement !== $('n_' + k)) $('n_' + k).value = full.robot[k];
  $('skipB').hidden = !full.skipped.length; put('skipS', `${full.skipped.length} files of TeamCode are not in the sim`); $('skip').textContent = ''; for (const s of full.skipped) { const d = document.createElement('div'); d.textContent = s; $('skip').append(d); }
  const r = $('runs'); r.textContent = ''; if (!full.runs.length) r.textContent = 'None yet. A finished TeleOp or match is saved here and in sim3d/runs.csv.'; else { const t = document.createElement('table'); t.className = 'runs'; const row = (a, c) => { const q = document.createElement('tr'); for (const v of a) { const d = document.createElement(c); d.textContent = v; q.append(d); } t.append(q); }; row(['when', 'points', 'tips', 'shots in'], 'th'); for (const q of [...full.runs].reverse().slice(0, 6)) row([q[0].slice(5) + ' ' + q[2], q[4], q[5], `${q[7]} / ${q[6]}`], 'td'); r.append(t); }
  paint();
}
const menu = on => { if (!on && !document.body.dataset.ran) return; $('menu').hidden = !on; send('pause', on && running() ? 1 : 0); if (on) $('go').focus(); }, running = () => { const s = states[states.length - 1]; return s && s[1] > 0 && s[1] !== 4; };
function start() { document.activeElement?.blur(); audio(); document.body.dataset.ran = 1; $('menu').hidden = true; full.selT = $('selT').value; full.selA = $('selA').value; send('play', opt.mode, full.selT, full.selA, full.blue ? 'blue' : 'red', full.far ? 'far' : 'near'); send('speed', opt.speed); prev.clear(); }
$('go').onclick = start; $('recomp').onclick = () => send('reload'); $('table').onchange = e => send('table', e.target.checked ? 1 : 0); for (const b of document.querySelectorAll('[data-k]')) b.onclick = () => { b.blur(); hot(b.dataset.k); };
$('selT').onchange = e => full.selT = e.target.value; $('selA').onchange = e => { full.selA = e.target.value; const p = full.pre?.[full.selA]; if (p && full.teleops.includes(p)) $('selT').value = p; };
const KEYS = [['Hold OPTIONS', 'start again (controller)'], ['W S / A D', 'drive / turn'], ['Shift', 'L1 intake'], ['Space', 'L2 + L1 shoot (as in the logs)'], ['Z', 'R2 shoot when ready'], ['Q', 'Circle unjam'], ['E', 'Triangle auto-fire'], ['F', 'Square flywheel'], ['G', 'Touchpad AIM / FIXED'], ['arrows', 'D-pad fixed spots'], ['X', 'Share forget CELL'], ['C', 'R1 freeze turret'], ['V', 'next camera'], ['1 2 3', 'stand left / middle / right (driver view)'], ['R', 'start again'], ['B', '4 POLLEN into the robot (shooting drill)'], ['N', 'human player: NECTAR now'], ['P', 'pause'], ['T', 'ball trails'], ['M', 'sound'], ['H', 'hide the panels'], ['Esc', 'menu']]; for (const [k, t] of KEYS) { const a = document.createElement('kbd'), b = document.createElement('span'); a.textContent = k; b.textContent = t; $('keys').append(a, b); }

// ===================== controller + keyboard =====================
const down = new Set(), kb = { y: 0, x: 0 }; let sent = '', sentT = 0, padOK = '', optT = 0;
addEventListener('keydown', e => { if (e.repeat || /INPUT|SELECT/.test(e.target.tagName) && e.key !== 'Escape' || e.ctrlKey || e.metaKey) return; if ([' ', 'ArrowUp', 'ArrowDown', 'ArrowLeft', 'ArrowRight'].includes(e.key) && $('menu').hidden) e.preventDefault(); down.add(e.code); if (e.key === 'Escape' || $('menu').hidden) hot(e.key.length === 1 ? e.key.toLowerCase() : e.key); });
addEventListener('keyup', e => down.delete(e.code)); addEventListener('blur', () => down.clear());
function hot(k) {
  if (k === 'Escape') menu($('menu').hidden); else if (k === 'v') { opt.cam = (opt.cam + 1) % CAMS.length; store.set('cam', opt.cam); camName(); } else if (k === 'r') start(); else if (k === 'b') send('refill'); else if (k === 'n') send('nectar'); else if (k === 'p') { const s = states.at(-1); send('pause', s && s[21] ? 0 : 1); }
  else if (k === 't') { opt.trail = !opt.trail; store.set('trail', opt.trail); } else if (k === 'm') { opt.sound = !opt.sound; store.set('sound', opt.sound); if (gain) gain.gain.value = opt.sound ? .5 : 0; } else if (k === 'h') document.body.classList.toggle('clean'); else if ('123'.includes(k)) { opt.seat = +k - 2; store.set('seat', opt.seat); } }
const camName = () => put('camb', 'Camera: ' + CAMS[opt.cam]); camName();
function readPad() { let best = null; for (const g of navigator.getGamepads?.() || []) if (g && g.connected && (!best || g.mapping === 'standard' && best.mapping !== 'standard')) best = g; return best; }
function keysToPad(dt) { const f = c => down.has(c) ? 1 : 0, ty = f('KeyS') - f('KeyW'), tx = f('KeyD') - f('KeyA'), go = (v, t) => Math.abs(t - v) <= dt * 7 ? t : v + Math.sign(t - v) * dt * 7; kb.y = go(kb.y, ty); kb.x = go(kb.x, tx * .75); }
function poll() {
  const g = readPad(), f = c => down.has(c), a = g ? g.axes : [0, 0, 0, 0], B = i => !!(g && g.buttons[i]?.pressed), V = i => g ? g.buttons[i]?.value || 0 : 0; let k = 0; for (let i = 0; i < 18; i++) if (B(i)) k |= 1 << i;
  const K = [['KeyQ', 1], ['KeyF', 2], ['KeyE', 3], ['ShiftLeft', 4], ['ShiftRight', 4], ['Space', 4], ['KeyC', 5], ['KeyX', 8], ['ArrowUp', 12], ['ArrowDown', 13], ['ArrowLeft', 14], ['ArrowRight', 15], ['KeyG', 17]]; if ($('menu').hidden) for (const [c, i] of K) if (f(c)) k |= 1 << i;
  const c = v => Math.max(-1, Math.min(1, v)), m = [c((a[0] || 0)), c((a[1] || 0) + kb.y), c((a[2] || 0) + kb.x), c(a[3] || 0), Math.max(V(6), f('Space') && $('menu').hidden ? 1 : 0), Math.max(V(7), f('KeyZ') ? 1 : 0)].map(v => v.toFixed(3)).join('\t') + '\t' + k, now = performance.now();
  if (m !== sent || now - sentT > 60) { send('p', m); sent = m; sentT = now; }
  if (B(9)) { if (!optT) optT = now; else if (optT > 0 && now - optT > 600) { optT = -1; start(); } } else optT = 0;
  const n = g ? (g.mapping === 'standard' ? '' : 'WRONG LAYOUT, use Chrome or Edge: ') + g.id.replace(/\s*\(.*$/, '') : 'no controller: press a button on it, or use the keyboard'; if (n !== padOK) { padOK = n; put('padn', n); put('padm', n); }
}
setInterval(poll, 4);

// ===================== sound =====================
let ac, gain, motor, fly, mg, fg; function audio() { if (ac) { ac.resume(); return; } try { ac = new AudioContext(); } catch { return; } gain = ac.createGain(); gain.gain.value = opt.sound ? .5 : 0; gain.connect(ac.destination); const mk = (type, cut) => { const o = ac.createOscillator(), f = ac.createBiquadFilter(), g = ac.createGain(); o.type = type; f.type = 'lowpass'; f.frequency.value = cut; g.gain.value = 0; o.connect(f).connect(g).connect(gain); o.start(); return [o, g]; };[motor, mg] = mk('sawtooth', 900);[fly, fg] = mk('triangle', 1400); }
let lastA = null; function hum(s) { if (!ac) return; const t = ac.currentTime, on = !s[21] && $('menu').hidden ? 1 : 0; let w = 0; if (lastA && s[0] > lastA[0]) w = (Math.abs(s[12] - lastA[1]) + Math.abs(s[13] - lastA[2])) / 2 / (s[0] - lastA[0]); else if (lastA) return; lastA = [s[0], s[12], s[13]]; motor.frequency.setTargetAtTime(50 + w * 14, t, .03); mg.gain.setTargetAtTime(on * Math.min(.07, w * .003), t, .04); fly.frequency.setTargetAtTime(40 + s[9] / 28 * 7, t, .03); fg.gain.setTargetAtTime(on * Math.min(.09, s[9] / 14000), t, .05); if (s[16] > .35) noise(.12, Math.min(.5, s[16] * .3), 260); }
function tone(f, d, v = .2, type = 'square', to) { if (!ac) return; const o = ac.createOscillator(), g = ac.createGain(), t = ac.currentTime; o.type = type; o.frequency.setValueAtTime(f, t); if (to) o.frequency.exponentialRampToValueAtTime(to, t + d); g.gain.setValueAtTime(v, t); g.gain.exponentialRampToValueAtTime(.001, t + d); o.connect(g).connect(gain); o.start(); o.stop(t + d); }
function noise(d, v, cut) { if (!ac) return; const n = ac.sampleRate * d | 0, b = ac.createBuffer(1, n, ac.sampleRate), c = b.getChannelData(0); for (let i = 0; i < n; i++) c[i] = (Math.random() * 2 - 1) * (1 - i / n) ** 2; const s = ac.createBufferSource(), f = ac.createBiquadFilter(), g = ac.createGain(); s.buffer = b; f.type = 'lowpass'; f.frequency.value = cut; g.gain.value = v; s.connect(f).connect(g).connect(gain); s.start(); }
function sound(k) { if (k === 1) noise(.05, .25, 900); else if (k === 2) noise(.09, .5, 1500); else if (k === 3) tone(880, .12, .12, 'sine', 1320); else if (k === 4) { noise(.25, .7, 400); tone(523, .3, .15, 'triangle', 1046); big('TIP', 700); } else if (k === 5) tone(220, .9, .3, 'sawtooth'); else if (k === 6) tone(440, .35, .3, 'sawtooth', 880); }

window.hx = { ren, cam, draw: t => draw(t), states: () => states, opt, hot, start, info: () => info, full: () => full }; // for tests
connect(); requestAnimationFrame(frame);
