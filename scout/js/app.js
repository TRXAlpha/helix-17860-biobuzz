// Waggle: the app. Data flow: refresh() -> readEvent() -> draw(). Every screen is one function that returns HTML.
import { Q, SEASON, day, newEvents } from './ftcscout.js';
import { Season } from './season.js';
import { readEvent, pickEvent, playable } from './event.js';
import { forMatch, forSeason } from './advice.js';
import { draft, pickOdds, random } from './forecast.js';
import { LEVELS, TOP, hasMatches } from './rules.js';
import { worth } from './model.js';
import { html, pc, nth, sign, clock, date, comb, ranks, range, history, honesty, tips, logo, ICON } from './ui.js';
import { get, set, recall, remember, answer } from './store.js';

const url = new URL(location), $ = q => document.querySelector(q), today = () => Date.now() / 864e5, isoDay = () => new Date().toLocaleDateString('sv');
const S = { team: +url.searchParams.get('team') || get('team', 0), code: url.searchParams.get('event') || null, at: url.searchParams.has('at') ? +url.searchParams.get('at') : null,
  notes: get('notes', {}), taken: get('taken', {}), mine: true, sort: 'worth', E: null, status: 'load' };
if (S.team) set('team', S.team);
const TAGS = ['Broke down', 'Fast', 'Good driver', 'Strong auto', 'Gets fouls', 'Do not pick'];

// ---------------------------------------------------------------- data

async function refresh(quick, force) {                      // quick: show what the phone has, force: ask the internet now
  if (!S.team && !S.code) return draw(); const goal = S.team + '/' + S.code; if (force) S.forced = goal; else if (S.forced === goal) return;    // a tap by the user wins
  const run = S.run = (S.run || 0) + 1, late = () => run !== S.run;      // only the newest call may draw
  clearTimeout(S.wait); S.wait = setTimeout(() => { if (!S.E && !S.error) { S.slow = true; draw(); } }, 5000);
  const age = quick ? Infinity : force ? 0 : live() ? 55 : 300;
  try {
    if (S.team) { const a = await answer('team' + S.team, Q.team(S.team), quick ? Infinity : 600); if (late()) return; if (!a.data.t) return fail(`Team ${S.team} does not exist.`); S.me = a.data.t; }
    const e = S.code ? null : pickEvent(S.me.events, isoDay()), code = S.code || e?.code; if (!code) return fail(`Team ${S.team} has no event this season yet.`, 1);
    const [a, b] = await Promise.all([answer('event' + code, Q.event(code), age), answer('past' + code, Q.past(code), quick ? Infinity : 3600)]); if (late()) return;
    if (!a.data.e) return fail(`There is no event ${code}.`);
    S.data = [a, b]; S.asOf = a.at; S.status = a.off ? 'off' : 'ok'; compute();
    const E = S.E, r = E?.e.regionCode; if (r && !E.quals.length && S.meets?.r !== r) answer('meets' + r, Q.meets(r), 86400).then(m => { S.meets = { r, list: m.data.l }; draw(); }).catch(() => {});
    return true;
  } catch (err) { if (late()) return; if (!S.E) fail('No answer from FTCScout, and nothing is saved for this event yet. Check the internet.', 1); else { S.status = 'off'; draw(); } console.warn(err); } finally { if (force) S.forced = null; }
}
const live = () => S.E && S.at === null && today() > S.E.start - .5 && today() < S.E.end + .8;
const fail = (text, soft) => { S.error = { text, soft }; S.E = null; S.status = 'off'; draw(); };

function compute() {
  const [a, b] = S.data, key = JSON.stringify([a.data.e.matches, S.at, S.taken[a.data.e.code], S.season.d.upto]);
  if (S.key === key) return S.drawn === location.hash ? pill() : draw(); S.key = key; S.error = null; S.odds = null;
  const done = (S.taken[a.data.e.code] || []); let E = readEvent(S.season, a.data.e, b.data.e, { at: S.at });
  if (done.length && !E.playoffs.known) E = readEvent(S.season, a.data.e, b.data.e, { at: S.at, done: done.map(p => p.map(t => E.field.ix.get(t))) });
  S.E = E; draw();
}

// Ratings of the whole world. Our server keeps a copy that is at most half a day old. The event on the screen does not need it:
// readEvent() learns the past matches of its teams from FTCScout. No server and a very old file: the phone does the work itself.
async function learn(force) {
  if (S.at !== null || (!force && Date.now() - get('learned', 0) < 432e5)) return; let s = S.season, n = 0;
  try { const r = await fetch('api/season'), d = r.ok && await r.json(); if (d && d.season === SEASON && d.upto >= s.d.upto && d.events.length > s.d.events.length) { n = d.events.length - s.d.events.length; s = new Season(d); } } catch { /* no server */ }
  if (force || today() - s.d.upto > 21) try {
    const m = s.model(), list = await newEvents(s.codes, s.d.upto - 14, today(), (a, b) => note(`Learning new events: ${a} of ${b}`));
    for (const [i, e] of list.entries()) { s.add(e, m); if (i % 8 === 7) await new Promise(f => setTimeout(f)); } n += list.length;
  } catch (e) { console.warn(e); if (force) note('No answer from FTCScout.'); return; }
  set('learned', Date.now()); if (n) { S.season = s; await remember('season', s.d); S.world = S.key = null; if (S.data) compute(); else draw(); } if (force) note(n ? `Learned ${n} new events.` : 'The ratings are already up to date.');
}

function world(t) {                                         // place of a team in the world and in its region, by rating
  const d = S.season.d; S.world ??= Object.entries(d.teams).filter(([, h]) => h.length > 1).map(([n, h]) => { const x = h.at(-1); return { t: +n, y: worth({ mu: x[1], own: x.slice(3, 6) }), r: d.events[h[1][0]][3] }; }).sort((a, b) => b.y - a.y);
  const i = S.world.findIndex(x => x.t === t); if (i < 0) return null; const R = S.world.filter(x => x.r === S.world[i].r);
  return { place: i + 1, of: S.world.length, region: S.world[i].r, rplace: R.findIndex(x => x.t === t) + 1, rof: R.length };
}

// ---------------------------------------------------------------- pieces

const has = (m, t) => m.red.ts.includes(t) || m.blue.ts.includes(t), T = t => S.E.teams.get(t), name = t => T(t)?.name || '';
const label = m => m.po ? m.final ? 'Final' : 'P' + m.series : 'Q' + m.num;
const team = (t, more) => html`<a class="team ${t === S.team ? 'me' : ''}" href="#/team/${t}"><b>${t}</b> <span>${name(t)}</span>${more}</a>`;
const plays = t => { const m = S.E.list.find(m => !m.played && has(m, t)); return m ? html`<small>plays ${label(m)}${start(m) ? ' at ' + clock(start(m), S.E.e.timezone) : ''}</small>` : ''; };
const flags = t => (S.notes[t]?.tags || []).map(x => html`<i class="flag">${x}</i>`);
const card = (title, body, side, kind) => html`<section class="card ${kind || ''}"><header><h2>${title}</h2>${side && html`<small>${side}</small>`}</header>${body}</section>`;
const start = m => m.at ? m.at + S.E.late * 6e4 : null;
const wait = m => { const n = S.E.list.filter(x => !x.played && !x.po === !m.po && x.id < m.id).length; return n ? `${n} match${n > 1 ? 'es' : ''} before it.` : 'This match is up next.'; };

const HEAD = ['Points', 'Tips', 'Leave', 'Park auto', 'Park end'];
function robots(list, extra) {                              // list: [[team, class], ...]; extra: one more column [title, value of a team]
  return html`<div class="scroll"><table class="robots"><thead><tr><th>Robot${[...HEAD, ...(extra ? [extra[0]] : [])].map(h => html`<th>${h}`)}</thead><tbody>${list.map(([x, c]) => html`<tr class="${c || ''}"><td>${team(x.t, flags(x.t))}<td><b>${x.n ? '' : '~'}${Math.round(x.worth)}</b><td>${x.n ? (Math.max(0, x.hive) / 20).toFixed(1) : '–'}${x.odds.map(o => html`<td class="${o < .5 ? 'low' : ''}">${x.n ? Math.round(100 * o) + '%' : '–'}`)}${extra && html`<td>${extra[1](x)}`}</tr>`)}</tbody></table></div>${list.some(([x]) => !x.n) && html`<p class="fine">~ No match yet this season. This is a guess from last season.</p>`}`;
}

function duel(m) {                                          // red against blue, with the chance to win
  const s = (c, side, p) => html`<div class="side ${c}"><strong>${pc(p)}</strong><div>${side.ts.map(t => team(t))}</div><small>${Math.round(m.say[c].total)} points expected</small></div>`;
  return html`<div class="duel">${s('red', m.red, m.say.p)}${s('blue', m.blue, 1 - m.say.p)}</div>${comb(m.say.p)}`;
}

function todo(m) {                                          // what our alliance should do in this match
  const red = m.red.ts.includes(S.team), us = (red ? m.red : m.blue).ts.map(T), them = (red ? m.blue : m.red).ts.map(T), a = forMatch(us, them), k = m.po ? 'win' : 'gain', val = x => m.po ? sign(100 * x[k], 0) + '%' : sign(x[k], 2) + ' RP';
  const min = m.po ? .015 : .04, weak = a.list.filter(x => !x.tip && x.from < .9 && x[k] > min).slice(0, 2), tip = a.list.find(x => x.tip), star = [...them].sort((x, y) => y.worth - x.worth)[0], out = [];
  if (!m.po && a.all.swarm - a.now.swarm > .04 && weak.reduce((x, y) => x + y.gain, 0) < .7 * (a.all.rp - a.now.rp)) out.push([`Both robots LEAVE and PARK. The SWARM point goes from ${pc(a.now.swarm)} to ${pc(a.all.swarm)}.`, sign(a.all.rp - a.now.rp, 2) + ' RP']);
  for (const x of weak) out.push([x.t === S.team ? `${x.what}. We do it in ${pc(x.from)} of matches.` : `Ask ${x.t} to ${x.what}. They do it in ${pc(x.from)} of matches.`, val(x)]);
  out.push([`One more HIVE TIP.`, val(tip)]);
  const p = red ? m.say.p : 1 - m.say.p, plan = p > .85 ? 'We should win this. Play clean and go for tips.' : p > .6 ? 'We are the favourite. No risks.' : p > .4 ? 'Coin flip. Small things decide it.' : p > .15 ? 'They are the favourite. We need a very good match.' : m.po ? 'Very hard to win.' : 'Very hard to win. Take the bonus points.';
  return html`<p class="plan">${plan} Watch ${star.t} ${star.name}: ${Math.round(star.worth)} points a match.</p><ol class="todo">${out.map(([t, v]) => html`<li><span>${t}</span><b>${v}</b></li>`)}</ol>`;
}

const chances = m => { const s = m.red.ts.includes(S.team) ? m.say.red : m.say.blue, p = m.red.ts.includes(S.team) ? m.say.p : 1 - m.say.p, x = [['Win', p, 3], ['Swarm', s.swarm, 1], ['Pollinator 1', s.pol1, 1], ['Pollinator 2', s.pol2, 1]];
  return html`<div class="tiles">${x.map(([n, q, w]) => html`<div><small>${n}</small><b>${pc(q)}</b><small>${w} RP</small></div>`)}</div>`; };

function row(m) {                                           // one line in a match list
  const w = m.played && m.red.tot !== m.blue.tot ? m.red.tot > m.blue.tot : null, right = w !== null && w === m.say.p > .5, side = (c, s, won) => html`<span class="al ${c} ${won ? 'won' : ''}">${s.ts.map(t => html`<b class="${t === S.team ? 'me' : ''}">${t}</b>`)}</span>`;
  return html`<li class="match ${!S.mine && has(m, S.team) ? 'mine' : ''}"><span class="no">${label(m)}<small>${m.played ? '' : start(m) ? clock(start(m), S.E.e.timezone) : ''}</small></span>${side('red', m.red, w === true)}${side('blue', m.blue, w === false)}
    <span class="res">${m.played ? html`<b>${m.red.tot}–${m.blue.tot}</b><small class="${w === null ? '' : right ? 'hit' : 'miss'}">${w === null ? 'tie' : right ? '✓ called it' : '✗ missed'}</small>` : html`<b class="${m.say.p > .5 ? 'r' : 'b'}">${pc(Math.max(m.say.p, 1 - m.say.p))}</b><small>${m.say.p > .5 ? 'red' : 'blue'} wins</small>`}</span></li>`;
}

// ---------------------------------------------------------------- screens

function now() {
  const { E } = S, me = T(S.team), next = E.list.find(m => !m.played && has(m, S.team)), out = [];
  if (!E.quals.length || !E.field) return before();
  if (!me) out.push(card('This event', html`<p>Team ${S.team || ''} is not at this event. You see the event as a visitor.</p>`));
  const show = next || (!me && E.list.find(m => !m.played));
  if (show) out.push(card(me ? 'Your next match' : 'Next match', html`<p class="fine">${wait(show)}${E.late > 4 ? ` The event runs ${E.late} minutes late.` : ''}</p>${duel(show)}${me && html`${!show.po && chances(show)}${todo(show)}`}${robots([...show.red.ts.map(t => [T(t), 'red']), ...show.blue.ts.map(t => [T(t), 'blue'])])}`, html`${label(show)}${start(show) ? ` · ${clock(start(show), E.e.timezone)}` : ''}`, 'hero'));
  else if (me) out.push(result(me));
  if (E.e.liveStreamURL && live()) out.push(html`<p class="lead"><a href="${/^https?:/.test(E.e.liveStreamURL) ? E.e.liveStreamURL : '#'}" target="_blank" rel="noopener">Watch the live stream</a></p>`);
  if (me && !E.qualsDone) out.push(outlook(me));
  if (me) { const L = E.list.filter(m => has(m, S.team) && m !== next); if (L.length) out.push(card('Your matches', html`<ul class="matches">${L.map(row)}</ul>`)); }
  if (E.playoffs.known) out.push(alliances());
  if (me) out.push(improve(me));
  if (E.hits.n) out.push(replay());
  return out;
}

function result(me) {
  const { E } = S, r = me.row, f = me.fc, over = E.qualsDone && (!E.withPlayoffs || E.list.filter(m => m.po).every(m => m.played) && E.playoffs.known), L = E.list.filter(m => m.played && has(m, S.team) && !m.po);
  const won = L.filter(m => m.red.tot !== m.blue.tot && m.red.ts.includes(S.team) === m.red.tot > m.blue.tot).length, tie = L.filter(m => m.red.tot === m.blue.tot).length;
  return card(over ? 'Your result' : 'After the quals', html`<div class="tiles"><div><small>Rank</small><b>${nth(r.rank)}</b></div><div><small>Ranking score</small><b>${r.rp.toFixed(2)}</b></div><div><small>Won, lost${tie ? ', tied' : ''}</small><b>${won}–${L.length - won - tie}${tie ? '–' + tie : ''}</b></div><div><small>Points a match</small><b>${Math.round(r.np)}</b></div></div>
    ${!over && html`<p>${E.playoffs.known ? `Chance to win the event: ${pc(f.win)}.` : 'Next is the alliance selection. Open Picks.'}</p>`}`);
}

function outlook(me) {
  const { E } = S, f = me.fc, po = E.withPlayoffs;
  return card('Where you will finish', html`<p class="big"><b>${f.low === f.high ? nth(f.low) : `${nth(f.low)} to ${nth(f.high)}`}</b> of ${E.teams.size}${E.played ? html`, now ${nth(me.row.rank)}` : ''}</p>${ranks(f)}
    ${po && html`<div class="tiles"><div><small>Lead an alliance</small><b>${pc(f.lead)}</b></div><div><small>Get picked</small><b>${pc(f.picked)}</b></div><div><small>Win the event</small><b>${pc(f.win)}</b></div><div><small>Adv. points</small><b>${Math.round(f.points)}</b></div></div>`}`, '80% chance');
}

function before() {                                         // the schedule is not out yet
  const { E } = S, me = T(S.team), days = Math.ceil(E.start - today()), out = [];
  if (me && E.carry) { const have = E.carry.get(S.team).length, need = TOP - have, w = need && E.fill.length ? E.alone ??= E.without(S.team) : null, meets = (S.meets?.list || []).filter(m => m.leagueCode === E.e.leagueCode && m.start >= isoDay() && day(m.start) < E.start).sort((a, b) => a.start < b.start ? -1 : 1);
    if (need) out.push(card(`You have ${have} of ${TOP} league matches`, html`<p class="big"><b>${need} to go.</b> Each missing match counts as zero in the ranking.</p>
      ${w && html`<table class="versus"><thead><tr><th><th>Likely rank<th>Lead an alliance</thead><tbody><tr><th>You play ${need} more<td><b>${me.fc.low}–${me.fc.high}</b><td><b>${pc(me.fc.lead)}</b><tr><th>You play none<td><b>${w.low}–${w.high}</b><td><b>${pc(w.lead)}</b></tbody></table>`}
      ${meets.length ? html`<h3>League Meets before the tournament</h3><ul class="plain">${meets.map(m => html`<li><b>${date(day(m.start), 1)}</b> ${m.name}<small>${m.location.city}</small></li>`)}</ul><p class="fine">Ask the host for a place. The best ${TOP} matches count, so more meets never hurt.</p>` : ''}`)); }
  if (me && E.field) out.push(outlook(me), improve(me));
  const top = [...E.teams.values()].sort((a, b) => b.worth - a.worth).slice(0, 8);
  out.push(card('Strongest robots', robots(top.map(x => [x])), `${E.teams.size} teams`));
  return html`<p class="lead">${LEVELS[E.e.type] || 'Event'}${days > 0 ? ` in ${days} day${days > 1 ? 's' : ''}` : ''}. The schedule is not out yet.${E.fill.length ? ' The forecast expects that every team plays its 10 league matches.' : ''}</p>${out}`;
}

function improve(me) {
  const a = forSeason(me, [...S.E.teams.values()]); if (!a.list.length) return ''; const max = Math.max(...a.list.map(x => x.gain));
  return card('What to improve first', html`<ul class="bars">${a.list.map(x => html`<li><span>${x.tip ? 'One more HIVE TIP' : `Always ${x.what}`}${x.from !== undefined ? html` <small>now ${pc(x.from)}</small>` : ''}</span><i style="width:${Math.max(1, 62 * x.gain / max)}%"></i><b>${sign(x.gain, 2)}</b></li>`)}</ul>`, 'ranking points a match');
}

const alliances = () => card('Alliances', html`<ol class="alliances">${S.E.playoffs.al.map((a, k) => a && !a.includes(undefined) ? html`<li><b>${k + 1}</b>${a.map(i => team(S.E.field.teams[i]))}<span>${pc(T(S.E.field.teams[a[0]]).fc.win)}</span></li>` : '')}</ol>`, 'chance to win');

function replay() {                                         // step back in time: what did the app say then?
  const { E } = S; return card('Does it work here?', html`<p>The app called <b>${E.hits.right} of ${E.hits.n}</b> matches right, always before the match.</p><label class="slide">Replay <input type="range" min="0" max="${E.total}" value="${E.played}" data-do="at" aria-label="Matches played"><b>${E.played} of ${E.total}</b></label>`);
}

const few = () => card('Not enough teams yet', html`<p>FTCScout lists ${S.E.teams.size} of the teams. Come back when the team list is complete.</p>`);

function rank() {
  if (!S.E.field) return few(); const { E } = S, N = E.teams.size, L = [...E.teams.values()].sort(E.played ? (a, b) => a.row.rank - b.row.rank : (a, b) => a.fc.mid - b.fc.mid || b.fc.rp - a.fc.rp), po = E.withPlayoffs;
  return html`${E.carry && html`<p class="lead">Your best 10 League Meet matches count here, as the rules say. FTCScout leaves them out of its table.</p>`}<section class="card"><table class="list"><thead><tr><th>${E.played ? 'Now' : ''}<th>Team<th>Score<th>Likely finish${po && html`<th>Lead`}</thead><tbody>${L.map((x, i) => html`<tr class="${x.t === S.team ? 'mine' : ''}"><td class="n">${E.played ? x.row.rank : i + 1}<td>${team(x.t)}<td>${(E.played ? x.row.rp : x.fc.rp).toFixed(2)}<td>${range(x.fc, N)}<small>${x.fc.low === x.fc.high ? x.fc.low : `${x.fc.low}–${x.fc.high}`}</small>${po && html`<td>${pc(x.fc.lead)}`}</tr>`)}</tbody></table></section>`;
}

function picks() {
  const { E } = S; if (!E.field) return few();
  if (!E.withPlayoffs) return card('No alliance selection', html`<p>${E.e.type === 'LeagueMeet' ? 'A League Meet has no playoffs. Your matches here count for the League Tournament.' : 'Most scrimmages have no playoffs.'}</p>`);
  if (E.playoffs.known) return alliances();
  const f = E.field, me = T(S.team), my = f.ix.get(S.team), order = [...E.teams.values()].sort(E.qualsDone ? (a, b) => a.row.rank - b.row.rank : (a, b) => a.fc.mid - b.fc.mid || b.fc.rp - a.fc.rp).map(x => f.ix.get(x.t)), done = (S.taken[E.ev] || []).map(p => p.map(t => f.ix.get(t))), gone = new Set(done.flat()), out = [];
  const lead = order.find(i => !gone.has(i)), k = done.length;
  if (E.qualsDone) out.push(card(k < E.n ? `Alliance ${k + 1} picks now` : 'Selection is done', html`<ol class="alliances">${done.map((a, q) => html`<li><b>${q + 1}</b>${a.map(i => team(f.teams[i]))}</li>`)}${k < E.n ? html`<li class="open"><b>${k + 1}</b>${team(f.teams[lead])}<span>picks…</span></li>` : ''}</ol><p class="fine">Tap Taken when a team is picked. Everything below follows.</p>${k > 0 && html`<button data-do="undo">Undo last pick</button>`}`));
  if (me && !gone.has(my)) {
    S.odds ??= odds(f, order, done, my, E); const o = S.odds, goal = Math.max(...o.list.map(x => x.win)) < .03 ? 'final' : 'win', step = x => Math.round(100 * x[goal]), row = x => { const t = T(f.teams[x.i]); return html`<tr><td>${team(t.t, [flags(t.t), plays(t.t)])}<td><b>${pc(x[goal])}</b><td class="${x.free < .5 ? 'low' : ''}">${pc(x.free)}<td>${Math.round(t.worth)}${E.qualsDone && k < E.n && html`<td><button data-do="take" data-t="${t.t}">Taken</button>`}</tr>`; };
    if (o.lead > .5) out.push(card('Best partners for you', html`<table class="list"><thead><tr><th>Team<th>${goal === 'win' ? 'Win event' : 'Reach final'}<th>Still free<th>Points${E.qualsDone && k < E.n && html`<th>`}</thead><tbody>${[...o.list].sort((a, b) => step(b) - step(a) || f.worth[b.i] - f.worth[a.i]).map(row)}</tbody></table><p class="fine">${goal === 'win' ? 'Win event: your chance to win the event' : 'Reach final: your chance to play in the final'} with this partner. Still free: the chance that nobody takes it before your turn.</p>`, E.qualsDone ? '' : 'if the quals end as expected'));
    else out.push(card('Who can pick you', html`<ul class="plain">${o.by.length ? o.by.map(([i, p]) => html`<li>${team(f.teams[i], flags(f.teams[i]))}<b class="r">${pc(p)}</b></li>`) : html`<li>Nobody, most likely. Show a strong match before the selection.</li>`}</ul><p class="fine">Talk to these teams first. ${E.qualsDone ? '' : `You have a ${pc(me.fc.lead)} chance to lead an alliance yourself.`}</p>`, `${pc(o.any)} to be picked`));
  }
  if (E.qualsDone && k < E.n) { const free = order.filter(i => !gone.has(i) && i !== lead); out.push(card('Still free', html`<table class="list"><thead><tr><th>Rank<th>Team<th>Points<th></thead><tbody>${free.map(i => { const t = T(f.teams[i]); return html`<tr class="${t.t === S.team ? 'mine' : ''}"><td class="n">${t.row.rank}<td>${team(t.t, flags(t.t))}<td>${Math.round(t.worth)}<td><button data-do="take" data-t="${t.t}">Taken</button></tr>`; })}</tbody></table>`)); }
  return out;
}

function odds(f, order, done, my, E) {                      // our role in the selection, and what each partner is worth
  const rnd = random(11), by = new Map(), R = 400; let lead = 0; for (let q = 0; q < R; q++) { const al = draft(f, order, E.n, rnd, done), a = al.find(a => a.includes(my)); if (a) a[0] === my ? lead++ : by.set(a[0], (by.get(a[0]) || 0) + 1); }
  const gone = new Set(done.flat()), bad = i => S.notes[f.teams[i]]?.tags?.includes('Do not pick'), options = order.filter(i => i !== my && !gone.has(i) && !bad(i)).sort((a, b) => f.worth[b] - f.worth[a]).slice(0, 12);
  return { lead: lead / R, any: [...by.values()].reduce((a, b) => a + b, 0) / R, by: [...by].map(([i, c]) => [i, c / R]).sort((a, b) => b[1] - a[1]).slice(0, 6), list: lead > R / 2 ? pickOdds({ field: f, order, done, lead: my, options, runs: 400, seed: 3 }).filter(x => x.free > .02) : [] };
}

function matchList() {
  const { E } = S, me = T(S.team), L = E.list.filter(m => !me || !S.mine || has(m, S.team));
  return html`<div class="chips">${me && [[true, 'Yours'], [false, 'All']].map(([v, n]) => html`<button data-do="mine" data-v="${v ? 1 : ''}" aria-pressed="${S.mine === v}">${n}</button>`)}</div>${L.length ? html`<section class="card"><ul class="matches">${L.map(row)}</ul></section>` : card('No matches yet', html`<p>The schedule comes out at the event.</p>`)}${tryIt()}${E.hits.n ? replay() : ''}`;
}

function tryIt() {                                          // any four robots against each other
  const v = S.what || [], ok = v.length === 4 && new Set(v).size === 4 && v.every(Boolean), q = ok && S.E.model.predict(v.slice(0, 2), v.slice(2), S.E.ev, S.E.now, S.E.region), m = q && { red: { ts: v.slice(0, 2) }, blue: { ts: v.slice(2) }, say: { p: q.p, red: q.red, blue: q.blue } };
  return card('Try any match', html`<form class="four" data-do="try">${[0, 1, 2, 3].map(i => html`<input name="t${i}" inputmode="numeric" class="${i < 2 ? 'r' : 'b'}" placeholder="${i < 2 ? 'Red' : 'Blue'} ${i % 2 + 1}" aria-label="${i < 2 ? 'Red' : 'Blue'} robot ${i % 2 + 1}" value="${v[i] || ''}">`)}<button class="go">Predict</button></form>${m && duel(m)}`);
}

function teams() {
  const key = { worth: x => x.worth, tips: x => x.hive, leave: x => x.odds[0], auto: x => x.odds[1], end: x => x.odds[2], grow: grow }, L = [...S.E.teams.values()].sort((a, b) => key[S.sort](b) - key[S.sort](a));
  return html`<div class="chips">${[['worth', 'Points'], ['tips', 'Tips'], ['leave', 'Leave'], ['auto', 'Park auto'], ['end', 'Park end'], ['grow', 'Growing']].map(([k, n]) => html`<button data-do="sort" data-v="${k}" aria-pressed="${S.sort === k}">${n}</button>`)}</div>
  <section class="card">${robots(L.map(x => [x, x.t === S.team ? 'mine' : '']), ['Growth', x => S.season.history(x.t).length && x.n ? sign(grow(x), 0) : '–'])}</section><p class="fine">Points: what the robot adds with an equal partner, fouls not counted. Growth: points since its first event.</p>`;
}
const grow = x => { const h = S.season.history(x.t)[0]; return h && x.n ? x.worth - worth(h) : -99; };

function teamPage(t) {
  const x = S.E && T(t), key = 'page' + t; if (!S[key]) { S[key] = {}; answer('team' + t, Q.team(t), 600).then(a => { S[key] = a.data.t || { none: 1 }; draw(); }).catch(() => { S[key] = { none: 1 }; draw(); }); }
  const d = S[key], h = S.season.history(t).map(p => ({ ...p, y: worth(p), sd: Math.sqrt(p.v) })), w = world(t), end = h.at(-1), cur = x && (!end || S.at !== null || end.day <= S.E.now) ? x : end && { worth: end.y, hive: end.mu, odds: end.own, sd: end.sd }, ev = new Map((d.events || []).map(e => [e.event.code, e.event.name]));
  if (x && E_new(x, h)) h.push({ day: S.E.now, y: x.worth, sd: x.sd, code: S.E.ev });
  const n = S.notes[t] || { tags: [], text: '' }, past = (d.matches || []).map(m => m.match).filter(m => m.scores && m.teams.length === 4).sort((a, b) => a.event.start < b.event.start ? 1 : a.event.start > b.event.start ? -1 : b.id - a.id);
  return html`<button class="backlink" data-do="back">${ICON.back} Back</button><h1>${t} ${x?.name || d.name || ''}</h1><p class="lead">${[d.location?.city, d.location?.country].filter(Boolean).join(', ')}${d.rookieYear ? `. First season ${d.rookieYear}.` : ''}${d.none && !x ? 'No data for this team.' : ''}</p>
    ${cur && card('This robot', html`<div class="tiles"><div><small>Points a match</small><b>${Math.round(cur.worth)}</b><small>± ${Math.round(cur.sd)}</small></div><div><small>Tips a match</small><b>${(Math.max(0, cur.hive) / 20).toFixed(1)}</b></div><div><small>World rank</small><b>${w ? w.place : '–'}</b><small>${w ? `of ${w.of}` : 'no match yet'}</small></div>${w?.region && html`<div><small>Rank in ${w.region}</small><b>${w.rplace}</b><small>of ${w.rof}</small></div>`}${x && html`<div><small>At this event</small><b>${nth(x.place)}</b><small>of ${S.E.teams.size}</small></div>`}</div><ul class="bars plainbars">${['Leave', 'Park in auto', 'Park at the end'].map((l, i) => html`<li><span>${l}</span><i style="width:${62 * cur.odds[i]}%"></i><b>${pc(cur.odds[i])}</b></li>`)}</ul>`)}
    ${h.length > 1 && card('Rating after each event', history(h, p => ev.get(p.code) || p.code), 'points a match')}
    ${card('Notes', html`<div class="chips">${TAGS.map(g => html`<button data-do="tag" data-t="${t}" data-v="${g}" aria-pressed="${n.tags.includes(g)}">${g}</button>`)}</div><textarea data-note="${t}" rows="3" placeholder="What the data cannot see" aria-label="Note for team ${t}">${n.text}</textarea>`, 'saved on this phone')}
    ${past.length ? card('Matches this season', html`<ul class="matches">${past.slice(0, 40).map(m => { const s = m.teams.find(q => q.teamNumber === t).alliance.toLowerCase(), o = s === 'red' ? 'blue' : 'red', a = m.scores[s].totalPoints, b = m.scores[o].totalPoints; return html`<li class="match past"><span class="no">${m.tournamentLevel === 'Quals' ? 'Q' + m.matchNum : 'P' + m.series}</span><span class="al ${s} won">${m.teams.filter(q => q.alliance.toLowerCase() === s).map(q => html`<b class="${q.teamNumber === t ? 'me' : ''}">${q.teamNumber}</b>`)}</span><span class="grow">${m.event.name}</span><span class="res"><b>${a}–${b}</b><small>${a > b ? 'won' : a < b ? 'lost' : 'tie'}</small></span></li>`; })}</ul>`) : ''}`;
}
const E_new = (x, h) => x.n && (!h.length || S.E.now > h.at(-1).day + .9) && S.E.played;

function about() {
  const p = S.season.d.proof, x = v => (100 * v).toFixed(1) + '%';
  return html`<button class="backlink" data-do="back">${ICON.back} Back</button><h1>How good is it?</h1>
    ${card('Tested on matches it had never seen', html`<div class="tiles"><div><small>Waggle</small><b>${x(p.right)}</b><small>right</small></div><div><small>OPR</small><b>${x(p.opr.right)}</b><small>right</small></div><div><small>They disagree in</small><b>${p.disagree}</b><small>matches</small></div><div><small>Then Waggle is right in</small><b>${pc(p.won / p.disagree)}</b></div></div><p class="fine">All ${p.matches.toLocaleString('en')} matches in the world from ${date(day(p.from))} to ${date(day(S.season.d.made))}. Both used only what was known before each match. OPR is the number that most FTC sites show.</p>`)}
    ${card('Does 80% mean 80%?', html`${honesty(p.buckets)}<p class="fine">Left: how often the favourite won, in %. Bottom: what the app said. A dot on the dashed line is honest.</p>`)}
    ${card('How it works', html`<ul class="dots"><li>Results come from FTCScout. LEAVE and PARK are known for each robot. The other points are split between the partners.</li><li>A strong robot counts about 1.4 times, its weak partner about 0.6 times. They share the same pollen. OPR does not know this.</li><li>The app plays the rest of the event 1,000 times. The picks of the captains follow 1,046 real picks of this season.</li><li>It cannot see a broken robot, a new gripper or a good driver. Write that in the notes.</li></ul>`)}
    <p class="fine">Data: FTCScout.org. Not made or approved by FIRST. Ratings include every event until ${date(S.season.d.upto)}.</p>`;
}

function hello() {
  return html`<div class="hello">${logo}<h1>Waggle</h1><p>The scout that needs no scouts. Type your team number. It finds your event, predicts every match and tells you who to pick.</p><form data-do="team"><input name="team" inputmode="numeric" pattern="[0-9]*" placeholder="Team number" aria-label="Team number" required><button class="go">Start</button></form>${S.error && html`<p class="fine">${S.error.text}</p>`}<p class="fine"><a href="#/about">How good is it?</a></p></div>`;
}

// ---------------------------------------------------------------- frame

const TABS = { now: ['Now', now], rank: ['Rank', rank], picks: ['Picks', picks], matches: ['Matches', matchList], teams: ['Teams', teams] };
const route = () => location.hash.slice(2).split('/');

function draw() {
  if (!S.season) return; const [a, b] = route(), tab = TABS[a] ? a : 'now', typing = document.activeElement?.matches('textarea,input:not([type=range])'); if (typing && S.drawn === location.hash) return pill();
  const body = a === 'about' ? about() : a === 'team' && +b ? teamPage(+b) : !S.team && !S.code ? hello() : S.E ? TABS[tab][1]() : S.error ? html`<div class="hello"><h1>Hm.</h1><p>${S.error.text}</p>${S.error.soft && html`<button data-do="refresh">Try again</button>`} <button data-do="menu">Choose a team or event</button></div>` : html`<div class="hello wait">${logo}<p>${S.slow ? 'FTCScout is slow right now. Still trying…' : 'Asking FTCScout…'}</p></div>`;
  const y = scrollY, same = S.drawn === location.hash; $('#view').innerHTML = html`${body}`; S.drawn = location.hash; scrollTo(0, same ? y : 0);
  $('#event').innerHTML = html`<span>${S.E ? S.E.e.name : 'Waggle'}</span>${ICON.down}`; pill();
  $('nav').hidden = !S.E; $('nav').innerHTML = html`${Object.entries(TABS).map(([k, [n]]) => html`<a href="#/${k}" ${k === tab && a !== 'team' && a !== 'about' ? html`aria-current="page"` : ''}>${ICON[k]}<span>${n}</span></a>`)}`;
}
function pill() { const m = Math.round((Date.now() - S.asOf) / 6e4); $('#pill').textContent = S.at !== null && S.E ? `Replay ${S.E.played}/${S.E.total}` : S.status === 'load' ? '…' : S.status === 'off' ? S.asOf ? `Offline · ${clock(S.asOf)}` : 'Offline' : live() ? m < 1 ? 'Live' : `${m} min ago` : m < 60 ? 'Up to date' : `From ${clock(S.asOf)}`; $('#pill').className = S.at !== null ? 'replay' : S.status === 'off' ? 'off' : live() ? 'live' : ''; }
let timer; function note(t) { const n = $('#note'); n.textContent = t; n.hidden = false; clearTimeout(timer); timer = setTimeout(() => { n.hidden = true; }, 3500); }

// FTCScout guesses a lot and ignores the limit: real hits first, our own country on top, at most 8
const plain = s => String(s).normalize('NFD').replace(/[\u0300-\u036f]/g, '').toLowerCase();
function sift({ teams, events }, q) {
  const hit = L => L.filter(x => plain(x.name).includes(plain(q))), near = !hit(teams).length && !hit(events).length, home = S.me?.location?.country, top = L => [...(near ? L.slice(0, 5) : hit(L))].filter(x => !x.type || hasMatches(x.type)).sort((a, b) => (b.location?.country === home) - (a.location?.country === home)).slice(0, 8);
  return { q, near, teams: top(teams), events: top(events) };
}

function menu(found) {
  if (!S.season) return;
  const E = playable(S.me?.events || []), item = e => html`<li><button data-do="event" data-v="${e.code}" class="${S.E?.ev === e.code ? 'on' : ''}"><b>${e.name}</b><small>${date(day(e.start))} · ${LEVELS[e.type] || 'Event'}${e.location?.city ? ` · ${e.location.city}` : ''}</small></button></li>`;
  $('#menu').innerHTML = html`<header><h2>Teams and events</h2><button data-do="close" aria-label="Close" autofocus>✕</button></header><form data-do="find"><input name="q" placeholder="Team or event, name or number" aria-label="Find a team or an event" value="${found?.q || ''}"><button class="go">Find</button></form>
    ${found ? html`${found.near && (found.teams.length + found.events.length) ? html`<p class="fine">No exact hit for “${found.q}”. Close ones:</p>` : ''}<ul class="plain pick">${found.events.map(item)}${found.teams.map(t => html`<li><button data-do="open" data-v="${t.number}"><b>${t.number} ${t.name}</b><small>${t.location.city}, ${t.location.country}</small></button></li>`)}${!found.events.length && !found.teams.length ? html`<li>Nothing found.</li>` : ''}</ul>` : html`${E.length ? html`<h3>Events of ${S.team} ${S.me.name}</h3><ul class="plain pick">${E.map(item)}</ul>` : ''}
    <ul class="plain pick"><li><button data-do="share">Share my notes<small>${Object.keys(S.notes).length} teams</small></button></li><li><button data-do="learn">Update all ratings<small>now from ${date(S.season.d.upto)}</small></button></li><li><button data-do="about">How good is it?</button></li><li><button data-do="change">Change my team<small>${S.team || ''}</small></button></li></ul>`}`;
  if (!$('#menu').open) $('#menu').showModal();
}

const DO = {
  menu: () => menu(), close: () => $('#menu').close(), refresh: async () => { S.at = null; S.error = null; S.key = null; if (await refresh(false, true)) note(S.status === 'ok' ? 'Up to date.' : 'No answer from FTCScout. This is the saved copy.'); }, back: () => history_back(), about: () => { $('#menu').close(); location.hash = '#/about'; }, learn: () => { $('#menu').close(); note('Looking for new events…'); learn(true); },
  event: v => { $('#menu').close(); S.code = v; S.at = null; S.key = null; S.E = null; S.status = 'load'; address(); draw(); refresh(); }, open: v => { $('#menu').close(); location.hash = '#/team/' + v; },
  change: () => { $('#menu').close(); S.team = 0; S.code = null; S.E = null; S.me = null; S.at = null; S.key = null; set('team', 0); address(); draw(); }, mine: v => { S.mine = !!v; draw(); }, sort: v => { S.sort = v; draw(); },
  take: (v, el) => { const E = S.E, f = E.field, L = S.taken[E.ev] ||= [], gone = new Set(L.flat()), lead = E.rank.map(r => r.t).find(t => !gone.has(t)); L.push([lead, +el.dataset.t]); set('taken', S.taken); compute(); }, undo: () => { S.taken[S.E.ev].pop(); set('taken', S.taken); compute(); },
  tag: (v, el) => { const n = S.notes[el.dataset.t] ||= { tags: [], text: '' }; n.tags = n.tags.includes(v) ? n.tags.filter(x => x !== v) : [...n.tags, v]; keepNote(el.dataset.t); S.odds = null; draw(); },
  share: async () => { const link = `${location.origin}${location.pathname}#/notes/${btoa(unescape(encodeURIComponent(JSON.stringify(S.notes)))).replace(/\+/g, '-').replace(/\//g, '_').replace(/=+$/, '')}`; try { if (navigator.share) await navigator.share({ title: 'Waggle notes', url: link }); else { await navigator.clipboard.writeText(link); note('Link copied. Send it to your team.'); } } catch { /* closed */ } },
};
const address = () => window.history.replaceState(null, '', location.pathname + (S.code ? `?${S.team ? `team=${S.team}&` : ''}event=${S.code}` : '') + '#/now');      // reload and share keep the event
const history_back = () => S.inside ? window.history.back() : location.hash = '#/now';
const keepNote = t => { const n = S.notes[t]; n.at = Date.now(); if (!n.tags.length && !n.text.trim()) delete S.notes[t]; set('notes', S.notes); };

function readNotes(code) {                                  // a link from a teammate: the newest note of each team wins
  try { const x = JSON.parse(decodeURIComponent(escape(atob(code.replace(/-/g, '+').replace(/_/g, '/'))))); let k = 0; for (const [t, n] of Object.entries(x)) if (+t && Array.isArray(n.tags) && typeof n.text === 'string' && !(S.notes[t]?.at >= n.at)) { S.notes[t] = { tags: n.tags.filter(g => TAGS.includes(g)), text: n.text.slice(0, 500), at: +n.at || 0 }; k++; } set('notes', S.notes); note(`${k} notes added.`); } catch { note('This link is broken.'); }
  window.history.replaceState(null, '', '#/teams');
}

addEventListener('click', e => { const b = e.target.closest('[data-do]'); if (b && b.tagName !== 'FORM' && b.tagName !== 'INPUT') DO[b.dataset.do]?.(b.dataset.v, b); });
addEventListener('submit', async e => { e.preventDefault(); const f = e.target, d = new FormData(f); if (f.dataset.do === 'try') { S.what = [0, 1, 2, 3].map(i => +d.get('t' + i)); document.activeElement.blur(); draw(); } else if (f.dataset.do === 'team') { S.team = +d.get('team') || 0; set('team', S.team); S.error = null; S.status = 'load'; document.activeElement.blur(); address(); draw(); refresh(); } else { const q = String(d.get('q')).trim(); if (/^\d+$/.test(q)) return DO.open(q); if (q) try { const { data } = await answer('find' + q.toLowerCase(), Q.find(q), 3600); menu(sift(data, q)); } catch { note('No internet.'); } } });
addEventListener('input', e => { const t = e.target.dataset.note; if (t) { (S.notes[t] ||= { tags: [], text: '' }).text = e.target.value; keepNote(t); } else if (e.target.dataset.do === 'at') e.target.nextElementSibling.textContent = `${e.target.value} of ${S.E.total}`; });
addEventListener('change', e => { if (e.target.dataset.do !== 'at') return; const v = +e.target.value; S.at = v >= S.E.total ? null : v; compute(); $('[data-do=at]')?.focus({ preventScroll: true }); });
addEventListener('hashchange', () => { S.inside = true; const [a, b] = route(); if (a === 'notes') readNotes(b); draw(); });
$('#menu').addEventListener('click', e => { if (e.target.id === 'menu' && e.clientY < e.target.getBoundingClientRect().top) e.target.close(); });
addEventListener('online', () => refresh()); addEventListener('offline', () => { S.status = 'off'; pill(); });
document.addEventListener('visibilitychange', () => { if (!document.hidden) refresh(); });
setInterval(() => { if (document.hidden) return; if (live()) refresh(); else pill(); }, 30000);

(async () => {
  tips(); draw(); const [file, own] = await Promise.all([fetch('data/season.json').then(r => r.json()), recall('season')]);
  S.season = new Season(own && own.data.season === SEASON && own.data.upto > file.upto ? own.data : file); if (route()[0] === 'notes') readNotes(route()[1]);
  draw(); await refresh(true); await refresh(); learn();
  if ('serviceWorker' in navigator && isSecureContext) navigator.serviceWorker.register('sw.js').catch(() => {});
})();
