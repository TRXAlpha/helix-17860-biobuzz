// What the model knew after every finished event of the season. The file data/season.json holds one of these.
import { Model } from './model.js';
import { day, matches } from './ftcscout.js';

const r = (x, k) => Math.round(x * k) / k;

export class Season {
  // d: { v (form of this file), league: { region: usual League Meet matches }, upto, world, events: [[code, start, type, region, league, matches, world level]], teams: { number: [points from past seasons, [event, mu, v, leave, park, park, n], ...] } }
  constructor(d) { this.d = d; this.codes = new Map(d.events.map((e, i) => [e[0], i])); }
  static empty(last) { return new Season({ v: 2, upto: 0, world: null, events: [], teams: Object.fromEntries([...last].map(([t, z]) => [t, [r(z, 100)]])) }); }

  // the model as it stood before this day (all of it when the day is not given)
  model(before = Infinity, only = null) {
    const { d } = this, last = new Map(), m = new Model(last); let level = null;
    for (const e of d.events) if (e[1] < before) level = e[6];
    for (const t of only || Object.keys(d.teams)) {
      const h = d.teams[t]; if (!h) continue; if (h[0] !== null) last.set(+t, h[0]);
      let k = h.length - 1; while (k > 0 && d.events[h[k][0]][1] >= before) k--;
      if (k > 0) { const [e, mu, v, l, a, p, n] = h[k]; m.teams.set(+t, { mu, v, own: [l, a, p], n, day: d.events[e][1], ev: d.events[e][0] }); }
    }
    if (d.world) m.world = { ...structuredClone(d.world), m: level ?? d.world.m };
    return m;
  }

  // learn one finished event. Gives back every prediction that it made on the way.
  add(e, m) {
    const list = matches(e).filter(x => x.played), said = [], k = this.d.events.length, seen = new Set(), start = Math.floor(day(e.start));
    for (const x of list) { said.push({ m: x, ...m.predict(x.red.ts, x.blue.ts, e.code, x.day, x.region) }); m.add(x); [...x.red.ts, ...x.blue.ts].forEach(t => seen.add(t)); }
    this.d.events.push([e.code, start, e.type, e.regionCode, e.leagueCode, list.length, r(m.world.m, 100)]); this.codes.set(e.code, k);
    for (const t of seen) { const s = m.teams.get(t); (this.d.teams[t] ??= [null]).push([k, r(s.mu, 10), r(s.v, 1), ...s.own.map(x => r(x, 100)), s.n]); }
    m.events.delete(e.code);
    this.d.world = m.world; this.d.upto = Math.max(this.d.upto, start);
    return said;
  }

  // rating history of one team: [{ code, day, mu, v, own, n }]
  history(t) { return (this.d.teams[t] || []).slice(1).map(([e, mu, v, l, a, p, n]) => ({ code: this.d.events[e][0], day: this.d.events[e][1], mu, v, own: [l, a, p], n })); }
}
