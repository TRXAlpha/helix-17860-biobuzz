// node --test scout/test/*.test.js      Real events, saved from FTCScout on 22 Dec 2026. No internet needed.
import test from 'node:test'; import assert from 'node:assert/strict'; import fs from 'node:fs'; import zlib from 'node:zlib';
import { Model, PAR } from '../js/model.js'; import { Season } from '../js/season.js'; import { readEvent, pickEvent } from '../js/event.js';
import { allianceCount, playBracket, qualPoints, table, top10, TOP } from '../js/rules.js'; import { answers, draft, pickOdds, random } from '../js/forecast.js';
import { forMatch, forSeason } from '../js/advice.js'; import { count, counted, summary, clean } from '../js/sheet.js'; import { html, pc, nth } from '../js/ui.js';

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
  const p = file.proof; assert.ok(p.matches > 5000 && p.right > p.opr.right + .03 && p.logloss < p.opr.logloss - .05, JSON.stringify(p)); 
  const n = p.buckets.reduce((a, b) => a + b[0], 0), gap = p.buckets.reduce((a, [k, said, was]) => a + k * Math.abs(said - was), 0) / n; assert.ok(gap < .025, 'mean gap between said and happened: ' + gap); for (const [k, said, was] of p.buckets) if (k > 300) near(said, was, .06, 'bucket');
});

test('League Meet: result, record, replay', () => {
  const E = open('ROPLM1'), me = E.teams.get(17860); assert.equal(E.teams.size, 19); assert.equal(E.qualsDone, true); assert.deepEqual([me.row.rank, +me.row.rp.toFixed(2)], [4, 3.83]);
  assert.deepEqual([E.hits.right, E.hits.n], [19, 28]); assert.equal(me.fc.low, 4); assert.equal(me.fc.high, 4);
  const R = open('ROPLM1', { at: 13 }), f = R.teams.get(17860).fc; assert.equal(R.played, 13); assert.equal(R.list.filter(m => m.played).length, 13); assert.ok(f.low <= 4 + 2 && f.high <= 12); near(f.ranks.reduce((a, b) => a + b, 0), 1000, 0);
  assert.deepEqual(R.list.slice(0, 13).map(m => m.say.p), E.list.slice(0, 13).map(m => m.say.p), 'a replay says the same as the live app did');
});

test('League Tournament before it starts: missing league matches cost ranks', () => {
  const E = open('ROBRLT', { runs: 600 }), me = E.teams.get(17860).fc, none = E.plan(17860, 0), five = E.plan(17860, 5), many = E.plan(17860, 25); assert.ok(none.rp < five.rp && five.rp < many.rp && none.lead < many.lead, 'more meets help'); assert.ok(E.usual >= 10 && E.lines.get(17860).length === 6); near(E.what(17860, 0).lead, me.lead, .08); assert.ok(E.what(17860, 60, [1, 1, 1]).win > me.win + .05, 'a better robot wins more'); assert.equal(E.quals.length, 0); assert.equal(E.carry.get(17860).length, 6); assert.ok(none.mid > me.mid + 3 && none.lead < me.lead / 2, `${none.mid} ${me.mid}`);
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

test('our own eyes: a share moves the partners apart, not their sum; a broken robot falls; nothing seen, nothing changes', () => {
  const o = { at: 13 }, A = open('ROPLM1', o), m = A.list.filter(m => m.played && m.red.np > 60).at(-1), [a, b] = m.red.ts, w = x => open('ROPLM1', { ...o, watch: { ROPLM1: { [m.id]: { red: x } } } }), mu = (E, t) => E.teams.get(t).hive, L = w(1), R = w(0);
  assert.ok(mu(L, a) > mu(A, a) + 2 && mu(L, b) < mu(A, b) - 1 && mu(R, a) < mu(A, a) - 2, 'who did the work'); assert.ok(L.teams.get(a).sd < A.teams.get(a).sd, 'and we are more sure');
  assert.deepEqual(open('ROPLM1', { ...o, watch: { ROPLM1: { 9999: { red: 1 } }, X: {} }, eyes: { 1: { tips: 3, at: 0 } } }).list.map(m => m.say.p), A.list.map(m => m.say.p));
  const now = open('ROBRLT', { runs: 100 }), sick = open('ROBRLT', { runs: 100, eyes: { 17860: { tips: 0, at: Date.parse('2026-12-20') } } }), fit = open('ROBRLT', { runs: 100, eyes: { 17860: { tips: 6, at: Date.parse('2026-12-20') } } }), old = open('ROBRLT', { runs: 100, eyes: { 17860: { tips: 6, at: Date.parse('2026-11-01') } } });
  assert.ok(mu(sick, 17860) < 15 && mu(fit, 17860) > 70 && fit.teams.get(17860).fc.win > now.teams.get(17860).fc.win, `${mu(sick, 17860)} ${mu(now, 17860)} ${mu(fit, 17860)}`); assert.equal(mu(old, 17860), mu(now, 17860), 'an old look loses against newer matches');
  const before = open('ROBRLT', { runs: 100, watch: { ROPLM1: Object.fromEntries(open('ROPLM1').list.map(m => [m.id, { red: m.red.ts[0] === 17860 ? 1 : m.red.ts[1] === 17860 ? 0 : .5, blue: m.blue.ts[0] === 17860 ? 1 : m.blue.ts[1] === 17860 ? 0 : .5 }])) } }); assert.ok(mu(before, 17860) > mu(now, 17860) + 5, 'what we saw at the last meet counts at the tournament');
});

test('match sheet: counts, accuracy, and the share goes into the ratings', () => {
  assert.deepEqual(count({ log: 'iimIIIM' }), { autoIn: 2, auto: 3, teleIn: 3, tele: 4, in: 5, all: 7 }); assert.equal(count().all, 0);
  const o = { at: 13 }, A = open('ROPLM1', o), m = A.list.filter(m => m.played && m.red.np > 60).at(-1), [a, b] = m.red.ts, x = n => ({ log: 'I'.repeat(n), at: 1 }), sheets = { ROPLM1: { [m.id]: { [a]: x(9), [b]: x(3) } } };
  assert.equal(counted(sheets, 'ROPLM1', m.id, [a, b]), .75); assert.equal(counted(sheets, 'ROPLM1', m.id, [a, 5]), undefined); assert.equal(counted({ E: { 1: { 1: x(1), 2: x(1) } } }, 'E', 1, [1, 2]), undefined, 'two balls prove nothing');
  const mu = E => E.teams.get(a).hive; assert.equal(mu(open('ROPLM1', { ...o, sheets })), mu(open('ROPLM1', { ...o, watch: { ROPLM1: { [m.id]: { red: .75 } } } }))); assert.equal(mu(open('ROPLM1', { ...o, sheets, watch: { ROPLM1: { [m.id]: { red: 0 } } } })), mu(open('ROPLM1', { ...o, watch: { ROPLM1: { [m.id]: { red: 0 } } } })), 'a tap beats the count');
  const s = summary({ E: { 1: { 7: { log: 'iIM', auto: 0, broke: 1, drive: 4, minor: 2 } }, 2: { 7: { log: 'III', auto: 1, broke: 0 } } } }, 7); assert.deepEqual([s.n, s.in, s.auto, s.broke, s.drive, s.fouls], [2, 2.5, .5, 1, 5, 1]); near(s.hit, 5 / 6, 1e-9); assert.equal(summary({}, 7), null);
  assert.deepEqual(clean({ at: 5, log: '<b>', auto: 9, broke: 1, minor: 1e9, x: 1 }), { log: '', at: 5, broke: 1 }); assert.equal(clean({ log: 'i' }), null); assert.equal(clean('x'), null);
});

test('invitation: yes and no have a price, a sure lead gets no invitation', () => {
  const E = open('USGAATLLT', { at: 23 }), f = E.field, order = E.rank.map(r => f.ix.get(r.t)), top = answers({ field: f, order, me: order[0], runs: 200 }), mid = answers({ field: f, order, me: order[E.n + 2], runs: 300 }); assert.equal(top.lead, 1); assert.deepEqual(top.by, []);
  assert.ok(mid.by.length && mid.any > 0 && mid.any + mid.lead <= 1 + 1e-9); for (const x of [...mid.by, mid.no]) for (const k of ['win', 'points']) assert.ok(Number.isFinite(x[k]) && x[k] >= 0); assert.ok(mid.no.lead >= mid.lead);
  for (let i = 0; i < 50; i++) { const al = draft(f, order, E.n, random(i), [], null, order[7]); assert.ok(!al.some(a => a[1] === order[7]), 'who says no is never picked'); assert.equal(new Set(al.flat()).size, 2 * E.n); }
});

test('screen: names cannot inject HTML', () => {
  assert.equal(String(html`<b title="${'"><img src=x onerror=alert(1)>'}">${['<i>', html`<u>${'&'}</u>`, false, null]}</b>`), '<b title="&#34;&#62;&#60;img src=x onerror=alert(1)&#62;">&#60;i&#62;<u>&#38;</u></b>');
  assert.deepEqual([pc(.004), pc(.5), pc(.996), pc(1), nth(11), nth(22), nth(103)], ['<1%', '50%', '>99%', '100%', '11th', '22nd', '103rd']);
});

test('practice: clock, stats, what costs points, safe input', async () => {
  const P = await import('../js/practice.js'), run = (o, taps) => { const r = { team: 1, mode: 'full', at: 1e12, log: '', when: '', ...o }; for (const [c, t] of taps) P.tap(r, c, t); return r; };
  assert.deepEqual([0, 29.9, 30, 38, 157.9, 158].map(s => P.phase('full', s).name), ['Auto', 'Auto', 'Change over', 'Teleop', 'Teleop', 'Time']); assert.equal(P.phase('full', 158).over, true); assert.equal(P.phase('drill', 100).over, false); assert.equal(P.phase('tele', 0).name, 'Teleop'); assert.equal(P.phase('auto', 31).over, true);
  const a = run({ works: 1, leave: 1, parkA: 1, parkE: 0 }, [['i', 2], ['i', 2.4], ['i', 2.8], ['m', 3.2], ['t', 5], ['i', 50], ['i', 50.4], ['m', 51], ['i', 62], ['i', 62.4], ['i', 74], ['t', 80]]), s = P.stats(a);
  assert.equal(a.log, 'iiimtIIMIIIT'); assert.deepEqual([s.in, s.all, s.autoIn, s.teleIn, s.teleAll, s.tips, s.autoTips, s.loads], [8, 10, 3, 5, 6, 2, 1, 3]); assert.equal(s.points, 48); assert.equal(s.cycle, 12); assert.ok(Math.abs(s.gap - .4) < 1e-9);
  P.untap(a); assert.equal(P.stats(a).tips, 1); P.tap(a, 't', 80); const bad = run({ at: 2e12, works: 0, leave: 0, parkA: 0, parkE: 1, wrong: [2] }, [['i', 50], ['i', 60]]), L = P.ours({ x: a, y: bad, z: { ...a, team: 2 } }, 1);
  assert.deepEqual(L.map(r => r.id), ['y', 'x']); const C = P.costs(L), of = w => C.find(c => c[0] === w); assert.equal(of('Make the auto safe')[1], 14); assert.equal(of('PARK at the end')[1], 2.5); assert.equal(of('LEAVE')[1], 1.5); assert.equal(of('Fix: Turret')[2], 'trouble in 1 of 2 runs'); assert.equal(of('Shoot better')[1], 2.5); assert.equal(P.honest(L), null); assert.equal(P.honest([...L, L[1]]).tips, 1);
  assert.equal(P.trend(L).now.points, 26.5); assert.deepEqual(P.costs([]), []); assert.equal(P.trend([]).now.points, null);
  const { s: _, id: __, ...plain } = L[1]; assert.deepEqual(P.clean(JSON.parse(JSON.stringify(plain))), plain); for (const x of [null, {}, { ...plain, mode: '__proto__' }, { ...plain, mode: 'constructor' }, { ...plain, log: '<img>' }, { ...plain, when: '00' }, { ...plain, team: '1' }]) assert.equal(P.clean(x), null); assert.deepEqual(P.clean({ ...plain, wrong: [2, 99, '<b>'], who: 5, leave: 7 }).wrong, [2]);
  const long = run({}, []); for (let i = 0; i < 500; i++) P.tap(long, 'i', 100); assert.equal(long.log.length, 400); assert.ok(P.okId(P.newId(Date.now(), 'aB_x1234'))); assert.ok(!P.okId('__proto__'));
});
