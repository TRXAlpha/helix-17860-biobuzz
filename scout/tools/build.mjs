// Builds data/season.json: node scout/tools/build.mjs   (about 2 minutes, needs only Node 20 or newer)
// It downloads this season and the last three from FTCScout, runs the model, and tests it against OPR on matches it has not seen.
import fs from 'node:fs';
import { ask, newEvents, SEASON } from '../js/ftcscout.js';
import { Model, PAR, fromPast } from '../js/model.js';
import { Season } from '../js/season.js';
import { proof } from './proof.mjs';

const dir = new URL('../data/', import.meta.url), cache = process.argv[2];
const keep = async (name, make) => { const f = cache && `${cache}/${name}.json`; if (f && fs.existsSync(f)) return JSON.parse(fs.readFileSync(f)); const d = await make(); if (f) fs.writeFileSync(f, JSON.stringify(d)); return d; };

// strength of every team in the last three seasons. Those games were different, so only "how many sigmas above average" counts.
const LEVEL = [30, 50, 60], t0 = e => Date.parse(e.start) / 864e5, NP = '{ totalPointsNp }';
async function old(k) {
  const y = SEASON - 1 - k, events = (await keep(String(y), async () => {
    const { list } = await ask(`{ list: eventsSearch(season: ${y}, hasMatches: true) { code type start regionCode remote } }`), L = list.filter(e => !e.remote), out = []; let i = 0;
    const work = async () => { while (i < L.length) { const p = L.slice(i, i += 14); const d = await ask('{' + p.map((e, k) => `e${k}: eventByCode(season: ${y}, code: "${e.code}") { matches { id tournamentLevel scores { ... on MatchScores${y} { red ${NP} blue ${NP} } } teams { teamNumber alliance } } }`).join(' ') + '}'); p.forEach((e, k) => out.push({ ...e, matches: d['e' + k]?.matches || [] })); } };
    await Promise.all([work(), work(), work()]); return out;
  })).filter(e => !e.remote).sort((a, b) => t0(a) - t0(b)), m = new Model(new Map(), { ...PAR, base: LEVEL[k], noise0: 60, noise1: 4, var0: 300, var1: 300, green: 0, gap: 0, bond: 0, back: 0 }); let n = 0;
  for (const e of events) for (const x of e.matches.sort((a, b) => (a.tournamentLevel !== 'Quals') - (b.tournamentLevel !== 'Quals') || a.id - b.id)) {
    const side = c => ({ ts: x.teams.filter(t => t.alliance === c).map(t => t.teamNumber), np: x.scores?.[c.toLowerCase()]?.totalPointsNp, own: [[0, 0, 0], [0, 0, 0]], gone: [0, 0] }), red = side('Red'), blue = side('Blue');
    if (red.ts.length === 2 && blue.ts.length === 2 && red.np >= 0 && blue.np >= 0) { m.add({ ev: e.code, day: t0(e), region: e.regionCode || '?', red, blue }); n++; }
  }
  const strong = [...m.teams].filter(([, s]) => s.n > 3), mean = strong.reduce((a, [, s]) => a + s.mu, 0) / strong.length, sd = Math.sqrt(strong.reduce((a, [, s]) => a + (s.mu - mean) ** 2, 0) / strong.length);
  console.log(`season ${y}: ${n} matches, ${strong.length} teams`); return { events, z: new Map(strong.map(([t, s]) => [t, Math.max(-2.5, Math.min(3.5, (s.mu - mean) / sd))])) };
}
const before = []; for (const k of [0, 1, 2]) before.push(await old(k));
const past = new Map([...new Set(before.flatMap(b => [...b.z.keys()]))].map(t => [t, fromPast(before.map(b => b.z.get(t)))]));

// how many League Meet matches a team usually has before its League Tournament, in each region (median of last season)
const meets = new Map(), usual = {};
for (const e of before[0].events) {
  const T = new Map(); for (const m of e.matches) if (m.tournamentLevel === 'Quals' && m.scores) for (const t of m.teams) T.set(t.teamNumber, (T.get(t.teamNumber) || 0) + 1);
  if (e.type === 'LeagueMeet') for (const [t, k] of T) meets.set(t, (meets.get(t) || 0) + k); if (e.type === 'LeagueTournament') for (const t of T.keys()) (usual[e.regionCode] ??= []).push(meets.get(t) || 0);
}
const league = Object.fromEntries(Object.entries(usual).filter(([, a]) => a.length > 20).map(([r, a]) => [r, a.sort((x, y) => x - y)[a.length >> 1]]));

const events = await keep('now', () => newEvents(new Set(), 0, Date.now() / 864e5, (a, b) => process.stdout.write(`\r${a}/${b} events `)));
const season = Season.empty(past), model = new Model(past), said = [];
for (const e of events) said.push(...season.add(e, model));
season.d.season = SEASON; season.d.league = league; season.d.made = new Date().toISOString().slice(0, 10); season.d.proof = proof(said);
console.log(`this season: ${events.length} events, ${said.length} matches, ${model.teams.size} teams`); console.log(season.d.proof);
fs.writeFileSync(new URL('season.json', dir), JSON.stringify(season.d)); console.log('season.json', (fs.statSync(new URL('season.json', dir)).size / 1e6).toFixed(2), 'MB');
