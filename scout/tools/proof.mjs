// How good are the predictions? Only matches after the tuning period count. OPR gets the same matches and the same information.
import { score } from '../js/score.js';
const FROM = Date.parse('2026-12-01') / 864e5, TUNE = Date.parse('2026-10-20') / 864e5;

export function opr(list) {                                  // least squares: alliance score = team + team
  const ix = new Map(), T = []; for (const m of list) for (const s of [m.red, m.blue]) for (const t of s.ts) if (!ix.has(t)) { ix.set(t, T.length); T.push(t); }
  const n = T.length, A = T.map((_, i) => { const r = new Float64Array(n + 1); r[i] = 1e-6; return r; });
  for (const m of list) for (const s of [m.red, m.blue]) { const [i, j] = s.ts.map(t => ix.get(t)); A[i][i]++; A[j][j]++; A[i][j]++; A[j][i]++; A[i][n] += s.np; A[j][n] += s.np; }
  for (let i = 0; i < n; i++) for (let k = i + 1; k < n; k++) { const f = A[k][i] / A[i][i]; if (f) for (let j = i; j <= n; j++) A[k][j] -= f * A[i][j]; }
  const x = new Float64Array(n); for (let i = n - 1; i >= 0; i--) { let s = A[i][n]; for (let j = i + 1; j < n; j++) s -= A[i][j] * x[j]; x[i] = s / A[i][i]; }
  return new Map(T.map((t, i) => [t, x[i]]));
}

export function proof(said) {
  const best = new Map(), rows = []; let ev = null, list = [], O = new Map();
  const close = () => { for (const [t, v] of O) best.set(t, Math.max(best.get(t) ?? -99, v)); };
  for (const q of said) {
    const m = q.m; if (m.ev !== ev) { close(); ev = m.ev; list = []; O = new Map(); }
    if (!m.po && list.length) O = opr(list);
    const g = t => O.get(t) ?? best.get(t) ?? 31, d = g(m.red.ts[0]) + g(m.red.ts[1]) - g(m.blue.ts[0]) - g(m.blue.ts[1]);
    if (m.red.tot !== m.blue.tot) rows.push({ day: m.day, p: q.p, d, y: +(m.red.tot > m.blue.tot) }); if (!m.po) list.push(m);
  }
  let k = .01, ll = 9; const tune = rows.filter(r => r.day >= TUNE && r.day < FROM), test = rows.filter(r => r.day >= FROM), pr = (r, c) => 1 / (1 + Math.exp(-c * r.d));
  for (let c = .005; c < .1; c *= 1.1) { const l = score(tune.map(r => [pr(r, c), r.y])).ll; if (l < ll) { ll = l; k = c; } }     // give OPR its best scale
  const a = score(test.map(r => [r.p, r.y])), b = score(test.map(r => [pr(r, k), r.y])), dis = test.filter(r => r.d && r.p > .5 !== r.d > 0), x = v => +v.toFixed(4);
  return { from: '2026-12-01', matches: a.n, right: x(a.acc), logloss: x(a.ll), opr: { right: x(b.acc), logloss: x(b.ll) }, disagree: dis.length, won: dis.filter(r => r.p > .5 === !!r.y).length, buckets: a.buckets.map(q => q.map(x)) };
}
