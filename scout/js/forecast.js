// Plays the rest of an event many times: the quals that are left, the ranking, the alliance selection and the playoffs.
import { pair, strength, pts, PTS, PAR } from './model.js';
import { allianceCount, better, hasPlayoffs, quals as perTeam, playBracket, qualPoints, pickPoints, top10, PLAYOFF, TOP } from './rules.js';

const PICK = { rating: 1.51, rank: 3.85 };                // how captains choose, learned from 1,046 real picks of this season

export function random(seed) {                            // same seed, same numbers: the screen does not flicker
  let a = seed >>> 0;
  return () => { a = a + 0x6D2B79F5 >>> 0; let t = Math.imul(a ^ a >>> 15, 1 | a); t = t + Math.imul(t ^ t >>> 7, 61 | t) ^ t; return ((t ^ t >>> 14) >>> 0) / 4294967296; };
}
const gauss = rnd => Math.sqrt(-2 * Math.log(1 - rnd())) * Math.cos(6.283185307 * rnd());

export class Field {
  // the robots of one event, with everything the model does not know for sure
  constructor(model, ev, day, region, teams) {
    this.bonds = teams.length < 80 ? teams.map((a, i) => teams.map((b, j) => i === j ? 0 : model.bond([a, b], ev))) : null;
    this.teams = teams; this.ix = new Map(teams.map((t, i) => [t, i]));
    const S = teams.map(t => model.team(t, ev, day, region)), { ix, C } = model.events.get(ev), k = teams.map(t => ix.get(t)), n = teams.length;
    this.mu = S.map(s => s.mu - model.p.green / (s.n + 1)); this.own = S.map(s => model.odds(s)); this.worth = S.map((s, i) => this.mu[i] + pts(s.own));
    this.L = Array.from({ length: n }, () => new Float64Array(n));                   // Cholesky: C = L * L'
    for (let i = 0; i < n; i++) for (let j = 0; j <= i; j++) {
      let s = C[k[i]][k[j]]; for (let x = 0; x < j; x++) s -= this.L[i][x] * this.L[j][x];
      this.L[i][j] = i === j ? Math.sqrt(Math.max(s, 1e-6)) : s / this.L[j][j];
    }
  }

  // the same event, but the alliances of robot i get more HIVE points (with an average partner), and it always does its LEAVE and PARK (own)
  better(i, hive, own) { const f = Object.assign(Object.create(Field.prototype), this); f.mu = [...this.mu]; f.own = [...this.own]; const avg = this.mu.reduce((a, b) => a + b, 0) / this.mu.length; if (hive) f.mu[i] = strength(pair(this.mu[i], avg).hive + hive, avg); if (own) f.own[i] = own; f.worth = f.mu.map((m, k) => m + pts(f.own[k])); return f; }

  // one possible truth: how strong each robot really is
  draw(rnd, z = this.mu.map(() => gauss(rnd))) { return this.mu.map((m, i) => { let s = m; for (let j = 0; j <= i; j++) s += this.L[i][j] * z[j]; return s; }); }

  // one score of alliance (i, j)
  play(mu, i, j, rnd) {
    const hive = pair(mu[i], mu[j]).hive + (this.bonds ? this.bonds[i][j] : 0), a = this.own[i], b = this.own[j]; let own = 0, mean = 0, v = 0;
    for (let k = 0; k < 3; k++) { const w = PTS[k], x = a[k], y = b[k]; if (rnd() < x) own += w; if (rnd() < y) own += w; mean += (x + y) * w; v += (x * (1 - x) + y * (1 - y)) * w * w; }
    const noise = PAR.noise0 + PAR.noise1 * Math.max(10, hive + mean), h = Math.max(0, hive + Math.sqrt(Math.max(noise * .3, noise - v)) * gauss(rnd));
    return { np: h + own, tips: Math.floor((h + 5) / 20), rp: (own >= 16) + (h >= 75) + (h >= 135) };
  }
}

// the alliance selection. order: team indexes, best rank first. done: picks that already happened [[lead, pick], ...].
// first: [lead, pick] forces this lead to take this pick. no: this team says no to everybody, and takes the strongest partner when it leads (rule T702).
export function draft(field, order, n, rnd, done = [], first = null, no = -1) {
  const gone = new Set(done.flat()), free = new Set(order.filter(t => !gone.has(t))), out = [], N = order.length, rank = new Map(order.map((t, r) => [t, r]));
  const m = field.worth.reduce((a, b) => a + b, 0) / N, sd = Math.sqrt(field.worth.reduce((a, b) => a + (b - m) ** 2, 0) / N) || 1;
  for (let k = 0; k < n; k++) {
    if (done[k]) { out.push(done[k]); continue; }
    const lead = order.find(t => free.has(t)); free.delete(lead); let pick = null;
    if (first && first[0] === lead && free.has(first[1])) pick = first[1];
    else if (lead === no) pick = [...free].reduce((a, b) => a === null || field.worth[b] > field.worth[a] ? b : a, null);
    else { let best = -1e9; for (const t of free) { if (t === no) continue; const u = PICK.rating * (field.worth[t] - m) / sd - PICK.rank * rank.get(t) / N - Math.log(-Math.log(rnd() || 1e-12)); if (u > best) { best = u; pick = t; } } }
    free.delete(pick); out.push([lead, pick]);
  }
  return out;
}

export function playoffs(field, mu, al, rnd, known) {      // al: alliances in order; known(i, game): true, false or undefined
  return playBracket(al.length, (b, r, i, g) => {
    const k = known?.(i, g); if (k !== undefined) return k;
    for (;;) { const x = field.play(mu, ...al[b - 1], rnd).np, y = field.play(mu, ...al[r - 1], rnd).np; if (x !== y) return y > x; }
  });
}

// e: { field, type, matches, carry, alliances, known, fill, keep, anew }. keep: the league matches that we already played in our head, one entry for each run.
// anew: play them again for these teams only (what if they play more, or get better?). Everything else meets the same luck. Gives for each team: rank spread, chance to lead, to be picked, to win.
export function forecast(e, runs = 1000, seed = 1) {
  const { field, matches } = e, T = field.teams, N = T.length, n = allianceCount(N), lt = !!e.carry, playoffsHere = (hasPlayoffs(e.type) || e.alliances || e.known) && N >= 4;
  const zero = () => ({ rp: 0, np: 0, tips: 0, auto: 0 }), base = T.map(t => { const s = zero(); let c = lt ? TOP : 0; for (const x of e.carry?.get(t) || []) add(s, x); return { s, c }; });
  const quals = matches.filter(m => !m.po), left = quals.filter(m => !m.played);
  for (const r of e.lines) { const i = field.ix.get(r.t); if (i !== undefined) { add(base[i].s, r); base[i].c++; } }
  const fill = (e.fill || []).map(([t, k]) => [field.ix.get(t), k, e.carry.get(t)]);        // k league matches that these teams will still play
  const out = T.map(t => ({ t, ranks: new Uint16Array(N), lead: 0, picked: 0, win: 0, final: 0, points: 0, rp: 0 }));
  for (let run = 0; run < runs; run++) {
    const luck = seed * 1000003 + run * 7919, rnd = random(luck + 1), kept = e.keep?.[run], z = kept?.z || (g => T.map(() => gauss(g)))(random(luck)), mu = field.draw(null, z), league = kept?.league || [], s = base.map(b => ({ ...b.s })), c = base.map(b => b.c);
    const play = (red, blue) => {                          // [i, i, surrogate, surrogate]
      const r = field.play(mu, red[0], red[1], rnd), b = field.play(mu, blue[0], blue[1], rnd);
      for (const [x, o, side] of [[r, b, red], [b, r, blue]]) { const rp = x.rp + (x.np > o.np ? 3 : x.np === o.np ? 1 : 0); [0, 1].forEach(q => { if (side[2 + q]) return; const i = side[q]; s[i].rp += rp; s[i].np += x.np; s[i].tips += x.tips; c[i]++; }); }
    };
    // rest of the league season
    for (const [i, k, had] of fill) {
      let sum = e.anew?.includes(i) ? null : league[i];
      if (!sum) {
        const own = random(luck + 104729 * (i + 1)), any = () => (i + 1 + Math.floor(own() * (N - 1))) % N, all = [...had]; sum = zero();
        for (let q = 0; q < k; q++) { const x = field.play(mu, i, any(), own), o = field.play(mu, any(), any(), own); all.push({ rp: x.rp + (x.np > o.np ? 3 : 0), np: x.np, tips: x.tips, auto: 0 }); }
        for (const x of top10(all)) add(sum, x); for (const x of had) add(sum, x, -1);       // only the best 10 count
        if (e.keep && !kept) league[i] = sum;
      }
      add(s[i], sum);
    }
    if (e.keep && !kept) e.keep[run] = { z, league };
    if (quals.length) for (const m of left) { const [r, b] = [m.red, m.blue].map(x => [...x.ts.map(t => field.ix.get(t)), ...x.sur]); if (![r[0], r[1], b[0], b[1]].includes(undefined)) play(r, b); }
    else for (let round = 0, bag = []; round < Math.ceil(N * perTeam(e.type) / 4); round++) {   // no schedule yet: invent one
      if (bag.length < 4) { const x = T.map((_, i) => i).filter(i => !bag.includes(i)); for (let i = x.length - 1; i > 0; i--) { const j = Math.floor(rnd() * (i + 1)); [x[i], x[j]] = [x[j], x[i]]; } bag = bag.concat(x); }
      const g = bag.splice(0, 4); if (g.length === 4) play([g[0], g[1], 0, 0], [g[2], g[3], 0, 0]);
    }
    s.forEach((x, i) => { const k = Math.max(1, c[i]); x.i = i; x.rp /= k; x.np /= k; x.tips /= k; x.auto /= k; });
    const order = [...s].sort(better).map(x => x.i); order.forEach((i, r) => { out[i].ranks[r]++; out[i].rp += s[i].rp; out[i].points += qualPoints(r + 1, N); });
    if (!playoffsHere) continue;
    const al = e.alliances || draft(field, order, n, rnd, e.done), place = playoffs(field, mu, al, rnd, e.known);
    al.forEach(([a, b], k) => { out[a].lead++; out[b].picked++; out[a].points += pickPoints(k + 1); out[b].points += pickPoints(k + 1); });
    place.forEach((k, q) => al[k - 1].forEach(i => { out[i].points += PLAYOFF[q]; if (q < 2) out[i].final++; if (!q) out[i].win++; }));
  }
  return out.map(o => { const at = q => { let s = 0; for (let r = 0; r < N; r++) if ((s += o.ranks[r]) >= q * runs) return r + 1; return N; };
    return { ...o, low: at(.1), mid: at(.5), high: at(.9), ...Object.fromEntries(['lead', 'picked', 'win', 'final', 'points', 'rp'].map(k => [k, o[k] / runs])) }; });
  function add(s, x, f = 1) { s.rp += f * x.rp; s.np += f * x.np; s.tips += f * x.tips; s.auto += f * x.auto; }
}

// What each possible partner is worth when `lead` picks: free = chance that nobody takes it before, win = chance to win the event with it.
export function pickOdds({ field, order, done = [], lead, options, runs = 400, seed = 1 }) {
  const n = allianceCount(order.length), K = 3;
  return options.map(t => {
    let free = 0, win = 0, final = 0;
    for (let k = 0; k < runs; k++) {
      const rnd = random(seed * 1000003 + k * 7919);        // every option meets the same luck in run k, so the comparison is fair
      const al = draft(field, order, n, rnd, done, [lead, t]), us = al.findIndex(a => a[0] === lead && a[1] === t) + 1; if (!us) continue;
      const mu = field.draw(rnd); free++; for (let q = 0; q < K; q++) { const place = playoffs(field, mu, al, rnd); win += place[0] === us; final += place[0] === us || place[1] === us; }
    }
    return { i: t, free: free / runs, win: free ? win / free / K : 0, final: free ? final / free / K : 0 };
  });
}

// Somebody asks us to join. Yes, or lead ourselves? Rule T702: after a no, nobody else may ask us, but we may still become a lead.
// by: for each team that may ask: p = chance that it asks us, win and points when we say yes. no: the same when we say no to everybody.
export function answers({ field, order, done = [], me, runs = 400, seed = 5 }) {
  const n = allianceCount(order.length), by = new Map(), rnds = k => random(seed * 1000003 + k * 7919); let lead = 0;
  const value = (al, k, mu, rnd) => { const place = playoffs(field, mu, al, rnd), q = place.indexOf(k); return { win: +!q, points: pickPoints(k) + (PLAYOFF[q] || 0) }; };
  const mean = (runs, make) => { const s = { n: 0, win: 0, points: 0 }; for (let k = 0; k < runs; k++) { const rnd = rnds(k), al = make(rnd), us = al.findIndex(a => a.includes(me)) + 1, mu = field.draw(rnd); if (us) { const x = value(al, us, mu, rnd); s.n++; s.win += x.win; s.points += x.points; } } return s; };
  for (let k = 0; k < runs; k++) { const a = draft(field, order, n, rnds(k), done).find(a => a.includes(me)); if (a) a[0] === me ? lead++ : by.set(a[0], (by.get(a[0]) || 0) + 1); }
  const no = mean(runs, rnd => draft(field, order, n, rnd, done, null, me)), any = [...by.values()].reduce((a, b) => a + b, 0) / runs;
  return { lead: lead / runs, any, no: { lead: no.n / runs, win: no.win / runs, points: no.points / runs },
    by: [...by].sort((a, b) => b[1] - a[1]).slice(0, 6).map(([i, c]) => { const y = mean(runs, rnd => draft(field, order, n, rnd, done, [i, me])); return { i, p: c / runs, win: y.win / (y.n || 1), points: y.points / (y.n || 1) }; }) };
}
