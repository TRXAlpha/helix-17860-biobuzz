// Team ratings and match predictions for BIOBUZZ. The app, the tests and the backtest all use this file.
//
// Points that a robot brings (fouls not counted):
//   own  = LEAVE + PARK. The field reports these for each robot, so we only average them.
//   hive = all the rest (HIVE TIPs, GARDEN, FLOWER). Only the alliance total is known, so we split it.
// Partners share the same pollen, so the stronger robot counts for more than the weaker one (gap).

export const PAR = {                            // tuned on 9,000 matches from 20 Oct to 30 Nov 2026
  base: .13, rookie: -.95,                      // first guess: world level; a team without any past season
  past: [4, 1.6, 1.2], pause: -2.65,            // points per sigma of strength 1, 2 and 3 seasons ago; no last season
  var0: 83, var1: 69, perDay: .8, perEvent: 28.5, // how unsure we are, and how fast old results lose value
  back: .156, backTo: 2.3,                      // between two events a rating drifts back to what the past seasons say
  growDay: .175, green: 4.4,                    // teams get better; a robot in its first matches gives less
  noise0: .3, noise1: 2.44,                     // spread of one alliance score: noise0 + noise1 * expected score
  gap: .53, gapSoft: 6.2,                       // strong robot x1.53, weak partner x0.47
  bond: .65, bondN: 4,                          // two partners that did better (or worse) together than expected
  clip: 3.1, sharp: .983, region: 11, worldN: 3400, ownPrior: .6, ownN: 3.6, soft: .28, fail: .005,
};
// what the past seasons say about a team, in points. z: strength 1, 2 and 3 seasons ago in sigmas (undefined: did not play)
export const fromPast = (z, p = PAR) => z.every(x => x === undefined) ? undefined : (z[0] === undefined ? p.pause : 0) + z.reduce((s, x, i) => s + p.past[i] * (x || 0), 0);
export const PTS = [3, 5, 5];                   // LEAVE, auto PARK, teleop PARK
const TIP4 = 75, TIP7 = 135;                    // hive points that mean 4 tips and 7 tips (20 each, minus rounding)

export const pts = own => own.reduce((s, x, i) => s + x * PTS[i], 0);   // own = [leave, auto park, teleop park], 0..1

export function phi(z) {                        // normal distribution
  const t = 1 / (1 + .2316419 * Math.abs(z)), q = .3989423 * Math.exp(-z * z / 2) * t *
    (.3193815 + t * (-.3565638 + t * (1.781478 + t * (-1.821256 + t * 1.330274))));
  return z > 0 ? 1 - q : q;
}

// expected hive points of two partners, and how much each one counts
export function pair(a, b, p = PAR) {
  const d = a - b, w = Math.sqrt(d * d + p.gapSoft ** 2);
  return { hive: a + b + p.gap * (w - p.gapSoft), ha: 1 + p.gap * d / w, hb: 1 - p.gap * d / w };
}

// the strength of a robot that makes this many hive points together with partner b (b = 0: alone on the field)
export function strength(points, b = 0) { let lo = -50, hi = 400; for (let i = 0; i < 30; i++) { const m = (lo + hi) / 2; if (pair(m, b).hive < points) lo = m; else hi = m; } return (lo + hi) / 2; }

// chance of the three bonus ranking points
export function bonus(a, b, hive, sd) {
  const q = [a[0], b[0], a[1], b[1], a[2], b[2]], w = [3, 3, 5, 5, 5, 5]; let swarm = 0;
  for (let c = 0; c < 64; c++) {
    let pr = 1, s = 0;
    for (let i = 0; i < 6; i++) { const on = c >> i & 1; pr *= on ? q[i] : 1 - q[i]; s += on * w[i]; }
    if (s >= 16) swarm += pr;
  }
  return { swarm, pol1: 1 - phi((TIP4 - hive) / sd), pol2: 1 - phi((TIP7 - hive) / sd) };
}

const CHANGED = 400, SEEN = 100;                // our own eyes: how much a robot can change, how exact we are (points squared)
const EYE = .15;                                // how wrong a scout is about who did more (share, 0..1)
const bondKey = ts => Math.min(...ts) + '-' + Math.max(...ts);

export class Model {
  // last: Map team -> points from past seasons (fromPast)
  constructor(last = new Map(), par = PAR) {
    this.p = par; this.last = last; this.teams = new Map(); this.events = new Map();
    this.world = { m: par.base, n: 30, own: [.5, .3, .6], reg: {} };
  }

  level(t, region) { const { p, world: w } = this, r = w.reg[region] || [0, 0]; return w.m + r[0] * r[1] / (r[1] + p.region); }

  // team t as it stands on this day, inside event ev
  team(t, ev, day, region) {
    const { p, world: w } = this; let s = this.teams.get(t), e = this.events.get(ev);
    if (!s) {
      const z = this.last.get(t);
      s = { mu: this.level(t, region) + (z ?? p.rookie), v: z === undefined ? p.var0 : p.var1, own: [...w.own], n: 0, day, ev: null };
      this.teams.set(t, s);
    }
    if (!e) this.events.set(ev, e = { ix: new Map(), C: [], bonds: new Map() });      // C: how the errors of two teams move together
    const dt = Math.max(0, day - s.day); let k = e.ix.get(t);
    if (s.ev !== ev) {
      if (s.n) {
        s.mu += p.back * (this.level(t, region) + p.backTo * (this.last.get(t) ?? p.rookie) - s.mu) + p.growDay * Math.min(dt, 40);
        s.v = s.v * (1 - p.back) ** 2 + p.perEvent;
      }
      s.v += p.perDay * dt; s.ev = ev;
      if (k === undefined) { k = e.C.length; e.ix.set(t, k); e.C.forEach(r => r.push(0)); e.C.push(new Array(k + 1).fill(0)); }
      e.C.forEach(r => { r[k] = 0; }); e.C[k].fill(0); e.C[k][k] = s.v;
    } else if (dt) s.v = e.C[k][k] += p.perDay * dt;
    s.day = Math.max(s.day, day);
    return s;
  }

  // points that two partners bring on top, learned from their matches together at this event (the playoffs!)
  bond(ts, ev) { const b = this.events.get(ev)?.bonds.get(bondKey(ts)); return b ? this.p.bond * b[0] / (b[1] + this.p.bondN) : 0; }

  // one alliance: ts = [team, team]
  side(ts, ev, day, region) {
    const { p } = this, [a, b] = ts.map(t => this.team(t, ev, day, region)), f = pair(a.mu, b.mu, p);
    const own = pts(a.own) + pts(b.own), bond = this.bond(ts, ev), hive = f.hive - p.green * (1 / (a.n + 1) + 1 / (b.n + 1)) + bond, total = hive + own;
    return { ...f, ts, a, b, own, bond, hive, total, noise: p.noise0 + p.noise1 * Math.max(10, total) };
  }

  // p = chance that red wins. Each side gets its expected points, its spread and its bonus chances.
  predict(red, blue, ev, day, region) {
    const r = this.side(red, ev, day, region), b = this.side(blue, ev, day, region), { ix, C } = this.events.get(ev);
    const k = [...red, ...blue].map(t => ix.get(t)), h = [r.ha, r.hb, -b.ha, -b.hb];
    const spread = is => is.reduce((v, x) => v + is.reduce((s, y) => s + h[x] * h[y] * C[k[x]][k[y]], 0), 0);
    r.sd = Math.sqrt(r.noise + spread([0, 1])); b.sd = Math.sqrt(b.noise + spread([2, 3]));
    for (const s of [r, b]) Object.assign(s, bonus(this.odds(s.a), this.odds(s.b), s.hive, s.sd));
    const sd = Math.sqrt(r.noise + b.noise + spread([0, 1, 2, 3])) / this.p.sharp;
    return { p: this.p.fail + (1 - 2 * this.p.fail) * phi((r.total - b.total) / sd), red: r, blue: b, sd };
  }

  // chance that a robot does its LEAVE, auto PARK and teleop PARK. A few matches prove little, so lean to the average.
  odds(s) { return s.own.map((x, i) => x + this.p.soft * (this.world.own[i] - x)); }

  // Kalman step: we saw `error` more than expected of (sum of weight * team). Every team of the event moves a bit.
  fix(ev, weights, error, noise) {
    const { ix, C } = this.events.get(ev), w = weights.map(([t, x]) => [ix.get(t), x]), g = C.map(r => w.reduce((s, [k, x]) => s + x * r[k], 0));
    const v = w.reduce((s, [k, x]) => s + x * g[k], 0) + noise, lim = this.p.clip * Math.sqrt(v), step = Math.max(-lim, Math.min(lim, error)) / v;
    C.forEach((r, j) => { const f = g[j] / v; if (f) for (let k = 0; k < r.length; k++) r[k] -= f * g[k]; });
    for (const [t, k] of ix) { const q = this.teams.get(t); if (q.ev === ev) { q.mu += g[k] * step; q.v = C[k][k]; } }
    return lim;
  }

  // our own eyes: alone on the field, this robot now makes so many TIPs in a match (0 = broken). Strong evidence, and the robot may have changed since its last match.
  see(t, ev, tips) {
    const { ix, C } = this.events.get(ev), k = ix.get(t), s = this.teams.get(t);
    C[k][k] += CHANGED; this.fix(ev, [[t, 1]], strength(20 * tips) - (s.mu - this.p.green / (s.n + 1)), SEEN);
  }

  // learn from one played match: { ev, day, region, red, blue }
  // side = { ts, np: points without fouls, own: [[leave, park, park], [...]], gone: [0, 0] (robot not on the field),
  //   share: how much of the HIVE work the first robot did, 0..1 (only when a scout watched) }
  add(m) {
    const { p } = this, sides = [m.red, m.blue].map(x => this.side(x.ts, m.ev, m.day, m.region)), { bonds } = this.events.get(m.ev);
    [m.red, m.blue].forEach((x, i) => {
      const s = sides[i], here = x.gone.map(g => +!g), both = here[0] && here[1]; if (!here[0] && !here[1]) return;
      const [ta, tb] = x.ts, hive = x.np - pts(x.own[0]) - pts(x.own[1]), f = pair(here[0] && s.a.mu, here[1] && s.b.mu, p), ha = both ? f.ha : here[0], hb = both ? f.hb : here[1];
      const ga = p.green / (s.a.n + 1), gb = p.green / (s.b.n + 1), expect = f.hive - here[0] * ga - here[1] * gb;
      const lim = this.fix(m.ev, [[ta, ha], [tb, hb]], hive - expect - (both ? s.bond / 2 : 0), s.noise);
      if (both) {
        const key = bondKey(x.ts), o = bonds.get(key) || [0, 0]; bonds.set(key, [o[0] + Math.max(-lim, Math.min(lim, hive - s.hive + s.bond)), o[1] + 1]);
        // a scout saw who did the work: that tells us the difference between the partners, not only the sum
        if (x.share !== undefined) this.fix(m.ev, [[ta, ha], [tb, -hb]], (2 * x.share - 1) * hive - (ha * s.a.mu - ga - hb * s.b.mu + gb), s.noise + (2 * EYE * hive) ** 2);
        if (Math.min(s.a.n, s.b.n) < 3) this.learnWorld(hive / 2, m.region);
      }
      [s.a, s.b].forEach((q, j) => {
        if (!here[j]) return;
        const mean = (old, n) => old.map((o, c) => o + (x.own[j][c] - o) / n);
        q.own = mean(q.own, Math.min(q.n + 1 + p.ownPrior, p.ownN));
        if (q.n < 3) this.world.own = mean(this.world.own, 500);
        q.n++;
      });
    });
  }

  // the level of new teams, in the world and in each region
  learnWorld(h, region) {
    const w = this.world, r = (w.reg[region] ??= [0, 0]);
    w.n = Math.min(w.n + .05, this.p.worldN); w.m += (h - w.m) / w.n;
    r[1] = Math.min(r[1] + 1, 400); r[0] += (h - w.m - r[0]) / r[1];
  }
}

// what one robot is worth when its partner is just as good: hive + leave + parks
export const worth = s => s.mu + pts(s.own);
