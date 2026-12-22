// Builds data/season.json: node scout/tools/build.mjs   (about 20 seconds, needs only Node 20 or newer)
// It downloads this season and last season from FTCScout, runs the model, and tests it against OPR on matches it has not seen.
import fs from 'node:fs';
import { ask, newEvents, SEASON } from '../js/ftcscout.js';
import { Model, PAR } from '../js/model.js';
import { Season } from '../js/season.js';
import { proof } from './proof.mjs';

const dir = new URL('../data/', import.meta.url), cache = process.argv[2];
const keep = async (name, make) => { const f = cache && `${cache}/${name}.json`; if (f && fs.existsSync(f)) return JSON.parse(fs.readFileSync(f)); const d = await make(); if (f) fs.writeFileSync(f, JSON.stringify(d)); return d; };

// strength of every team at the end of last season. That game was different, so only "how many sigmas above average" counts.
const last = await keep('last', async () => {
  const y = SEASON - 1, { list } = await ask(`{ list: eventsSearch(season: ${y}, hasMatches: true) { code start regionCode remote } }`), out = []; let i = 0;
  const work = async () => { while (i < list.length) { const p = list.slice(i, i += 14); const d = await ask('{' + p.map((e, k) => `e${k}: eventByCode(season: ${y}, code: "${e.code}") { matches { id tournamentLevel scores { ... on MatchScores${y} { red { totalPointsNp } blue { totalPointsNp } } } teams { teamNumber alliance } } }`).join(' ') + '}'); p.forEach((e, k) => out.push({ ...e, matches: d['e' + k]?.matches || [] })); } };
  await Promise.all([work(), work(), work()]); return out;
});
const old = new Model(new Map(), { ...PAR, base: 30, noise0: 60, noise1: 4, var0: 300, var1: 300, green: 0, gap: 0 });
const t0 = e => Date.parse(e.start) / 864e5; let n = 0;
for (const e of last.filter(e => !e.remote).sort((a, b) => t0(a) - t0(b))) for (const m of e.matches.sort((a, b) => (a.tournamentLevel !== 'Quals') - (b.tournamentLevel !== 'Quals') || a.id - b.id)) {
  const side = c => ({ ts: m.teams.filter(t => t.alliance === c).map(t => t.teamNumber), np: m.scores?.[c.toLowerCase()]?.totalPointsNp, own: [[0, 0, 0], [0, 0, 0]], gone: [0, 0] }), red = side('Red'), blue = side('Blue');
  if (red.ts.length === 2 && blue.ts.length === 2 && red.np >= 0 && blue.np >= 0) { old.add({ ev: e.code, day: t0(e), region: e.regionCode || '?', red, blue }); n++; }
}
const strong = [...old.teams].filter(([, s]) => s.n > 3), mean = strong.reduce((a, [, s]) => a + s.mu, 0) / strong.length, sd = Math.sqrt(strong.reduce((a, [, s]) => a + (s.mu - mean) ** 2, 0) / strong.length);
const z = new Map(strong.map(([t, s]) => [t, Math.max(-2.5, Math.min(3.5, (s.mu - mean) / sd))]));
console.log(`last season: ${n} matches, ${z.size} teams`);

const events = await keep('now', () => newEvents(new Set(), 0, Date.now() / 864e5, (a, b) => process.stdout.write(`\r${a}/${b} events `)));
const season = Season.empty(z), model = new Model(z), said = [];
for (const e of events) said.push(...season.add(e, model));
season.d.season = SEASON; season.d.made = new Date().toISOString().slice(0, 10); season.d.proof = proof(said);
console.log(`this season: ${events.length} events, ${said.length} matches, ${model.teams.size} teams`); console.log(season.d.proof);
fs.writeFileSync(new URL('season.json', dir), JSON.stringify(season.d)); console.log('season.json', (fs.statSync(new URL('season.json', dir)).size / 1e6).toFixed(2), 'MB');
