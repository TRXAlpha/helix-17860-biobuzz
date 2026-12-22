// node --test scout/test/*.test.js      Real events, saved from FTCScout on 22 Dec 2026. No internet needed.
import test from 'node:test'; import assert from 'node:assert/strict'; import fs from 'node:fs'; import zlib from 'node:zlib';
import { Model, PAR } from '../js/model.js'; import { Season } from '../js/season.js'; import { readEvent, pickEvent } from '../js/event.js';
import { allianceCount, playBracket, qualPoints, table, top10, TOP } from '../js/rules.js'; import { draft, pickOdds, random } from '../js/forecast.js';
import { forMatch, forSeason } from '../js/advice.js'; import { html, pc, nth } from '../js/ui.js';

const read = f => JSON.parse(fs.readFileSync(new URL(f, import.meta.url))), file = read('../data/season.json'), season = new Season(file);
const saved = c => JSON.parse(zlib.gunzipSync(fs.readFileSync(new URL(`data/${c}.json.gz`, import.meta.url)))), today = Date.parse('2026-12-22') / 864e5;
const open = (c, o) => { const { event, past } = saved(c); return readEvent(season, event.e || event, past.e || past, { today, ...o }); };
const near = (a, b, d, what) => assert.ok(Math.abs(a - b) <= d, `${what || ''} ${a} is not ${b} ± ${d}`);

test('rules: alliances, brackets, points', () => {
  assert.deepEqual([10, 11, 20, 21, 40, 41].map(allianceCount), [2, 4, 4, 6, 6, 8]);
  for (const n of [2, 4, 6, 8]) assert.deepEqual(playBracket(n, (b, r) => r < b), [1, 2, 3, 4].slice(0, n === 2 ? 2 : 4), `${n} alliances, the better one always wins`);
  for (const n of [4, 6, 8]) { const rnd = random(n); for (let i = 0; i < 200; i++) { const p = playBracket(n, () => rnd() < .5); assert.equal(new Set(p).size, p.length); assert.ok(p.every(x => x >= 1 && x <= n)); } }
  assert.equal(qualPoints(1, 24), 16); for (let r = 2; r <= 24; r++) assert.ok(qualPoints(r, 24) <= qualPoints(r - 1, 24) && qualPoints(r, 24) >= 1);
});

test('league: the best 10 count, a missing match is a zero', () => {
  const x = rp => ({ rp, np: 0, tips: 0, auto: 0 }), carry = new Map([[1, top10(Array.from({ length: 12 }, (_, i) => x(i < 2 ? 0 : 6)))], [2, top10([x(6), x(6), x(6)])]]), T = table([], [1, 2], carry);
  assert.equal(TOP, 10); assert.deepEqual(T.map(r => [r.t, r.rank, r.rp]), [[1, 1, 6], [2, 2, 1.8]]);
});

test('model: sides are symmetric, the stronger robot wins, no NaN', () => {
  const m = season.model(), d = file.upto, q = m.predict([21455, 15996], [17860, 19064], 'X', d, 'RO'), w = m.predict([17860, 19064], [21455, 15996], 'X', d, 'RO');
  near(q.p + w.p, 1, 1e-9); assert.ok(q.p > .5); for (const s of [q.red, q.blue]) for (const k of ['total', 'hive', 'sd', 'swarm', 'pol1', 'pol2']) assert.ok(Number.isFinite(s[k]), k);
  for (const [t, s] of m.teams) assert.ok(Number.isFinite(s.mu) && s.v > 0 && s.own.every(o => o >= 0 && o <= 1), t);
  const n = m.predict([1, 2], [3, 999999], 'Y', d, '?'); assert.ok(n.p > 0 && n.p < 1, 'teams that nobody knows');
});

test('proof: better than OPR and honest', () => {
  const p = file.proof; assert.ok(p.matches > 5000 && p.right > p.opr.right + .03 && p.logloss < p.opr.logloss - .05, JSON.stringify(p)); for (const [n, said, was] of p.buckets) if (n > 300) near(said, was, .045, 'bucket');
});

test('League Meet: result, record, replay', () => {
  const E = open('ROPLM1'), me = E.teams.get(17860); assert.equal(E.teams.size, 19); assert.equal(E.qualsDone, true); assert.deepEqual([me.row.rank, +me.row.rp.toFixed(2)], [4, 3.83]);
  assert.deepEqual([E.hits.right, E.hits.n], [20, 28]); assert.equal(me.fc.low, 4); assert.equal(me.fc.high, 4);
  const R = open('ROPLM1', { at: 13 }), f = R.teams.get(17860).fc; assert.equal(R.played, 13); assert.equal(R.list.filter(m => m.played).length, 13); assert.ok(f.low <= 4 + 2 && f.high <= 12); near(f.ranks.reduce((a, b) => a + b, 0), 1000, 0);
  assert.deepEqual(R.list.slice(0, 13).map(m => m.say.p), E.list.slice(0, 13).map(m => m.say.p), 'a replay says the same as the live app did');
});

test('League Tournament before it starts: missing league matches cost ranks', () => {
  const E = open('ROBRLT', { runs: 600 }), me = E.teams.get(17860).fc, none = E.without(17860); assert.equal(E.quals.length, 0); assert.equal(E.carry.get(17860).length, 6); assert.ok(none.mid > me.mid + 3 && none.lead < me.lead / 2, `${none.mid} ${me.mid}`);
  const sum = k => [...E.teams.values()].reduce((a, x) => a + x.fc[k], 0); near(sum('lead'), E.n, 1e-6, 'leads'); near(sum('picked'), E.n, 1e-6, 'picks'); near(sum('win'), 2, 1e-6, 'winners');
});

test('an event with 0 to 3 teams on the list does not crash', () => {
  for (const n of [0, 1, 2, 3]) { const { event, past } = structuredClone(saved('ROBRLT')), e = event.e || event, p = past.e || past; e.teams = e.teams.slice(0, n); p.teams = p.teams.slice(0, n); const E = readEvent(season, e, p, { today }); assert.equal(E.teams.size, n); assert.equal(E.field, null); assert.deepEqual(E.fill, []); }
});

test('League Tournament with playoffs: captains follow our ranking, not the table without league matches', () => {
  const E = open('USGAATLLT'), rank = t => E.teams.get(t).row.rank, free = new Set([...E.teams.keys()]); assert.equal(E.playoffs.known, true);
  for (const a of E.playoffs.al) { const [x, y] = a.map(i => E.field.teams[i]), best = Math.min(...[...free].map(rank)); assert.equal(Math.min(rank(x), rank(y)), best); free.delete(x); free.delete(y); }
});

test('selection: nobody twice, picks that happened stay, odds are odds', () => {
  const E = open('USGAATLLT', { at: 23 }), f = E.field, order = E.rank.map(r => f.ix.get(r.t)), rnd = random(5), done = [[order[0], order[3]]];
  for (let i = 0; i < 100; i++) { const al = draft(f, order, E.n, rnd, done); assert.equal(al.length, E.n); assert.equal(new Set(al.flat()).size, 2 * E.n); assert.deepEqual(al[0], done[0]); }
  for (const o of pickOdds({ field: f, order, lead: order[0], options: order.slice(1, 6), runs: 100 })) { assert.ok(o.free === 1 && o.win >= 0 && o.win <= o.final && o.final <= 1); }
});

test('advice: every change helps, a perfect robot has nothing to learn there', () => {
  const E = open('ROPLM1', { at: 13 }), t = n => E.teams.get(n), a = forMatch([t(37249), t(17860)], [t(19082), t(25590)]); for (const x of a.list) assert.ok(x.gain >= -1e-9, x.what); assert.ok(a.all.swarm > .95);
  const s = forSeason({ ...t(17860), odds: [1, 1, 1] }, [...E.teams.values()]); for (const x of s.list) if (!x.tip) near(x.gain, 0, 1e-9); assert.ok(s.list[0].tip); assert.deepEqual(forSeason(t(17860), []).list, []);
});

test('the event to show: running, else next, else last', () => {
  const E = [['a', '2026-11-28', '2026-11-28'], ['b', '2027-02-20', '2027-02-21']].map(([code, start, end]) => ({ event: { code, start, end } })), at = d => pickEvent(E, d)?.code;
  assert.deepEqual(['2026-11-01', '2026-11-28', '2026-11-29', '2027-02-21', '2027-02-22'].map(at), ['a', 'a', 'b', 'b', 'b']); assert.equal(pickEvent([], '2027-01-01'), null);
  const more = [{ event: { code: 'k', type: 'Kickoff', start: '2026-12-01', end: '2026-12-01' } }, ...E, { event: { code: 'w', type: 'Workshop', start: '2027-03-01', end: '2027-03-01' } }]; assert.equal(pickEvent(more, '2026-12-01').code, 'b'); assert.equal(pickEvent(more, '2027-02-28').code, 'b', 'no workshop, no kickoff');
  const two = [{ event: { code: 'parent', start: '2027-04-28', end: '2027-05-01' } }, { event: { code: 'division', start: '2027-04-28', end: '2027-05-01', hasMatches: true } }]; assert.equal(pickEvent(two, '2027-04-29').code, 'division');
});

test('every event type gives a sane forecast before the schedule is out', () => {
  for (const type of ['LeagueMeet', 'Qualifier', 'SuperQualifier', 'Championship', 'Premier', 'FIRSTChampionship', 'NonAdvancement', 'Pilot', 'SomethingNew']) {
    const { event, past } = structuredClone(saved('ROBRLT')), e = event.e || event; e.type = type; const E = readEvent(season, e, past.e || past, { today, runs: 200 }), all = [...E.teams.values()].map(x => x.fc), wins = all.reduce((a, f) => a + f.win, 0);
    assert.ok(all.every(f => f.rp > .5 && f.rp < 6 && f.low <= f.mid && f.mid <= f.high), type); near(wins, E.withPlayoffs ? 2 : 0, 1e-6, type); assert.equal(E.withPlayoffs, !['LeagueMeet', 'NonAdvancement'].includes(type)); const best = [...E.teams.values()].sort((a, b) => b.worth - a.worth); assert.ok(best[0].fc.mid < best.at(-1).fc.mid - 5, type);
  }
});

test('screen: names cannot inject HTML', () => {
  assert.equal(String(html`<b title="${'"><img src=x onerror=alert(1)>'}">${['<i>', html`<u>${'&'}</u>`, false, null]}</b>`), '<b title="&#34;&#62;&#60;img src=x onerror=alert(1)&#62;">&#60;i&#62;<u>&#38;</u></b>');
  assert.deepEqual([pc(.004), pc(.5), pc(.996), pc(1), nth(11), nth(22), nth(103)], ['<1%', '50%', '>99%', '100%', '11th', '22nd', '103rd']);
});
