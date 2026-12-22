// Everything the app knows about one event: ratings, predictions, ranking and forecast.
import { day, matches, convert } from './ftcscout.js';
import { table, line, top10, allianceCount, hasPlayoffs, hasMatches, BRACKET, TOP } from './rules.js';
import { Field, forecast } from './forecast.js';
import { worth } from './model.js';
import { counted } from './sheet.js';

// e, past: answers of the questions Q.event and Q.past. at: pretend that only this many matches are played (replay).
// sheets: the match sheets of our scouts (sheet.js).
// watch: { event: { match id: { red, blue } } } = who did more, seen by us. eyes: { team: { tips, at } } = what a robot does now, seen by us.
export function readEvent(season, e, past, { at = null, done = [], runs = 1000, today = Date.now() / 864e5, watch = {}, eyes = {}, sheets = {} } = {}) {
  const start = day(e.start), ev = e.code, region = e.regionCode || '?', seen = new Set();
  let list = matches(e); const total = list.filter(m => m.played).length;
  if (at !== null) list = list.filter((m, i) => i < at || !m.po).map((m, i) => i < at ? m : { ...m, played: false });

  // what our own people saw: who did the work in a match
  const judged = m => { for (const c of ['red', 'blue']) { const x = watch[m.ev]?.[m.id]?.[c] ?? counted(sheets, m.ev, m.id, m[c].ts); if (x !== undefined) m[c].share = x; } return m; }; list.forEach(judged);

  // the teams, their names, and what they did before this event
  const before = past.teams.flatMap(t => t.team.matches.map(x => x.match)).filter(m => m.event.code !== ev && day(m.event.start) < start && !seen.has(m.event.code + m.id) && seen.add(m.event.code + m.id))
    .map(m => { const c = convert(m, m.event); return c && { ...c, type: m.event.type, first: day(m.event.start) }; }).filter(m => m?.played)
    .sort((a, b) => a.first - b.first || (a.ev < b.ev ? -1 : a.ev > b.ev ? 1 : a.po - b.po || a.id - b.id));
  const info = new Map(e.teams.map(t => [t.teamNumber, { name: t.team.name, city: t.team.location?.city }]));
  const playing = [...new Set(list.filter(m => !m.po).flatMap(m => [...m.red.ts, ...m.blue.ts]))], teams = playing.length ? playing : [...info.keys()];
  const lines = new Map(); for (const m of before) if (m.type === 'LeagueMeet' && !m.po) for (const [s, o] of [[m.red, m.blue], [m.blue, m.red]])
    s.ts.forEach((t, i) => { if (!s.sur[i]) (lines.get(t) || lines.set(t, []).get(t)).push(line(s, o, i)); });
  const carry = e.type === 'LeagueTournament' ? new Map(teams.map(t => [t, top10(lines.get(t) || [])])) : null;

  // the model before the event, then match by match: first say it, then learn from it
  // the file does not know what we saw at older events: go back to the first one that we watched and learn again from there
  const cut = Math.min(Math.floor(start), ...before.map(judged).filter(m => m.red.share !== undefined || m.blue.share !== undefined).map(m => Math.floor(m.first)));
  const model = season.model(cut); for (const m of before) if (m.first >= cut || !season.codes.has(m.ev)) model.add(m);
  const prior = new Map(teams.map(t => [t, model.teams.get(t)?.n || 0]));
  const say = m => { const q = model.predict(m.red.ts, m.blue.ts, ev, m.day, region), s = x => ({ total: x.total, hive: x.hive, sd: x.sd, swarm: x.swarm, pol1: x.pol1, pol2: x.pol2 }); m.say = { p: q.p, red: s(q.red), blue: s(q.blue) }; };
  // what our own people saw of a robot, in the order of time. A match that came later knows better.
  let open = Object.entries(eyes).map(([t, x]) => ({ t: +t, tips: x.tips, day: x.at / 864e5 })).filter(x => teams.includes(x.t) && x.day > (prior.get(x.t) ? model.teams.get(x.t).day : 0));
  const look = until => { open = open.filter(x => { if (x.day > until) return true; model.team(x.t, ev, Math.max(start, model.teams.get(x.t)?.day || 0), region); model.see(x.t, ev, x.tips); return false; }); };
  for (const m of list) if (m.played) { look(m.day); say(m); model.add(m); } if (at === null) look(Infinity); for (const m of list) if (!m.played) say(m);

  const rank = table(list, teams, carry), last = list.filter(m => m.played).at(-1), now = last ? last.day : start;
  const field = teams.length >= 4 ? new Field(model, ev, now, region, teams) : null, N = teams.length, n = allianceCount(N);
  const quals = list.filter(m => !m.po), qualsDone = quals.length > 0 && quals.every(m => m.played);
  const po = playoffState(list, n, field), picks = po.known ? po.al : done;
  // a League Tournament that is still days away: the teams will play more League Meets before it, as many as in this region last season
  const usual = season.d.league?.[region] || 15, played = t => lines.get(t)?.length || 0, fill = field && carry && !quals.length && start > today + 1 ? teams.map(t => [t, Math.max(0, usual - played(t))]).filter(x => x[1]) : [];
  const keep = fill.length ? [] : null, run = (fill, k, f = field, anew) => forecast({ field: f, keep, anew, type: e.type, matches: list, carry, fill, lines: rankLines(list), alliances: po.full ? po.al : null, done: picks, known: po.winner }, k, 7 + list.length + (last?.id || 0));
  const fc = field && run(fill, fill.length ? runs * .4 : runs);
  const plan = (t, k) => run([...fill.filter(x => x[0] !== t), [t, Math.min(k, 60)]], runs * .3, field, [field.ix.get(t)]).find(x => x.t === t);      // what if team t plays k more league matches
  const what = (t, hive, own) => run(fill, runs * .3, field.better(field.ix.get(t), hive, own), [field.ix.get(t)]).find(x => x.t === t);      // what if its robot gets better
  const by = new Map(teams.map(t => { const s = model.team(t, ev, now, region); return [t, { t, name: info.get(t)?.name || 'Team ' + t, city: info.get(t)?.city, worth: worth(s), hive: s.mu, sd: Math.sqrt(s.v), odds: model.odds(s), n: s.n, before: prior.get(t) }]; }));
  rank.forEach(r => Object.assign(by.get(r.t), { row: r })); fc?.forEach(f => Object.assign(by.get(f.t), { fc: f }));
  [...by.values()].sort((a, b) => b.worth - a.worth).forEach((x, i) => { x.place = i + 1; });
  const ok = list.filter(m => m.played && m.red.tot !== m.blue.tot);
  return { e, ev, region, start, end: day(e.end), list, total, teams: by, rank, carry, lines, fill, usual, plan, what, model, field, quals, qualsDone, playoffs: po, withPlayoffs: !!field && (hasPlayoffs(e.type) || po.known), n, now,
    hits: { n: ok.length, right: ok.filter(m => m.say.p > .5 === m.red.tot > m.blue.tot).length }, late: delay(list), played: list.filter(m => m.played).length };
}

const rankLines = list => list.filter(m => m.played && !m.po).flatMap(m => [[m.red, m.blue], [m.blue, m.red]].flatMap(([s, o]) => s.ts.map((t, i) => s.sur[i] ? null : { t, ...line(s, o, i) }))).filter(Boolean);

// how many minutes the event is behind its schedule
function delay(list) {
  const d = list.filter(m => m.played && m.real && m.at).slice(-3).map(m => (m.real - m.at) / 6e4).sort((a, b) => a - b), x = d[d.length >> 1];
  return x > 0 && x < 240 ? Math.round(x) : 0;
}

// alliances and results of the playoffs, as far as they are known
function playoffState(list, n, field) {
  const po = list.filter(m => m.po), al = [], games = {}, K = BRACKET[n].length, slot = m => m.final || m.series >= K ? K - 1 : m.series - 1;
  if (!po.length || !field) return { al, known: false, full: false };
  for (const m of po) { const i = slot(m); (games[i] ??= []).push(m); }
  BRACKET[n].forEach((pair, i) => pair.forEach((x, c) => { const m = games[i]?.[0]; if (m && x[0] === 'A') al[+x.slice(1) - 1] ??= (c ? m.red : m.blue).ts.map(t => field.ix.get(t)); }));
  const full = al.filter(a => a && !a.includes(undefined)).length === n;
  return { al, known: al.some(Boolean), full, games, winner: (i, g) => { const m = (games[i] || []).filter(m => m.played && m.red.tot !== m.blue.tot)[g]; return m && m.red.tot > m.blue.tot; } };
}

export const playable = events => events.map(x => x.event).filter(e => hasMatches(e.type)).sort((a, b) => a.start < b.start ? -1 : 1);      // no kickoffs, no workshops

// the event to show: running now, else the next one, else the last one
export function pickEvent(events, today) {
  const E = playable(events), now = E.filter(e => e.start <= today && today <= e.end);
  return now.find(e => e.hasMatches) || now[0] || E.find(e => e.start > today) || E.filter(e => e.hasMatches).at(-1) || E.at(-1) || null;
}
