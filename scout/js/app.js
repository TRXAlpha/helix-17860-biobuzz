// Waggle: the app. Data flow: refresh() -> readEvent() -> draw(). Every screen is one function that returns HTML.
import { Q, SEASON, day, newEvents } from './ftcscout.js';
import { Season } from './season.js';
import { readEvent, pickEvent, playable } from './event.js';
import { forMatch, forSeason } from './advice.js';
import { answers, pickOdds } from './forecast.js';
import { LEVELS, TOP, hasMatches } from './rules.js';
import { worth } from './model.js';
import { html, pc, nth, sign, clock, date, comb, ranks, range, history, honesty, runChart, tips, logo, ICON } from './ui.js';
import { ASK, FOULS, count, counted, summary, clean } from './sheet.js';
import * as P from './practice.js';
import { Room, b64, un64, newSecret, isSecret } from './room.js';
import { get, set, recall, remember, answer } from './store.js';

const url = new URL(location), $ = q => document.querySelector(q), today = () => Date.now() / 864e5, isoDay = () => new Date().toLocaleDateString('sv');
const S = { team: +url.searchParams.get('team') || get('team', 0), code: url.searchParams.get('event') || null, at: url.searchParams.has('at') ? +url.searchParams.get('at') : null,
  notes: get('notes', {}), watch: get('watch', {}), eyes: get('eyes', {}), sheets: get('sheets', {}), seat: get('seat', null), crew: get('crew', {}), runs: get('runs', {}), clock: get('clock', null), who: get('who', ''), mode: 'full', dev: get('dev', ''), taken: get('taken', {}), mine: true, sort: 'worth', E: null, status: 'load' };
if (S.team) set('team', S.team); if (!S.dev) set('dev', S.dev = newSecret().slice(0, 8).replace(/\W/g, 'x'));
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

// the counts that change a rating: a match that is not played yet has no score to split
const tellers = e => { const done = new Set(e.matches.filter(m => m.scores).map(m => String(m.id))); return Object.entries(S.sheets).flatMap(([ev, L]) => Object.entries(L).filter(([id]) => ev !== e.code || done.has(id)).map(([id, M]) => [ev, id, ...Object.entries(M).map(([t, x]) => t + ':' + count(x).in)])); };
function compute() {
  const [a, b] = S.data; if (route()[0] === 'sheet' && S.E?.ev === a.data.e.code) return pill();     // a scout is counting: no long sums now, leaving the sheet does them
  const key = JSON.stringify([a.data.e.matches, S.at, S.taken[a.data.e.code], S.season.d.upto, S.watch, S.eyes, tellers(a.data.e)]);
  if (S.key === key) return S.drawn === location.hash ? pill() : draw(); S.key = key; S.error = null; S.odds = null;
  const done = (S.taken[a.data.e.code] || []), own = { at: S.at, watch: S.watch, eyes: S.eyes, sheets: S.sheets }; let E = readEvent(S.season, a.data.e, b.data.e, own);
  if (done.length && !E.playoffs.known) E = readEvent(S.season, a.data.e, b.data.e, { ...own, done: done.map(p => p.map(t => E.field.ix.get(t))) });
  S.E = E; draw();
}

// Ratings of the whole world. Our server keeps a copy that is at most half a day old. The event on the screen does not need it:
// readEvent() learns the past matches of its teams from FTCScout. No server and a very old file: the phone does the work itself.
async function learn(force) {
  if (S.at !== null || (!force && Date.now() - get('learned', 0) < 432e5)) return; let s = S.season, n = 0;
  try { const r = await fetch('api/season'), d = r.ok && await r.json(); if (d && d.season === SEASON && d.v === s.d.v && d.upto >= s.d.upto && d.events.length > s.d.events.length) { n = d.events.length - s.d.events.length; s = new Season(d); } } catch { /* no server */ }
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
const broke = t => { const s = summary(S.sheets, t); return s?.broke ? [`broke ${s.broke} of ${s.n}`] : []; };
const flags = t => [...(S.eyes[t] ? [S.eyes[t].tips ? `${S.eyes[t].tips} tips alone` : 'broken'] : []), ...broke(t), ...(S.notes[t]?.tags || [])].map(x => html`<i class="flag">${x}</i>`);
// Slow sums: draw the screen first, then do the jobs one by one, then draw again. Gives null until all are done.
function slowly(key, jobs) {
  const E = S.E, done = []; if (E[key] === undefined) { E[key] = null; const step = () => { if (S.E !== E) return; if (done.length < jobs.length) { done.push(jobs[done.length]()); return setTimeout(step, 20); } E[key] = done; if (S.drawn === location.hash && !['picks', 'team'].includes(route()[0])) draw(); }; setTimeout(step, 80); }
  return E[key];
}
const card = (title, body, side, kind) => html`<section class="card ${kind || ''}"><header><h2>${title}</h2>${side && html`<small>${side}</small>`}</header>${body}</section>`;
const start = m => m.at ? m.at + S.E.late * 6e4 : null;
const wait = m => { const n = S.E.list.filter(x => !x.played && !x.po === !m.po && x.id < m.id).length; return n ? `${n} match${n > 1 ? 'es' : ''} before it.` : 'This match is up next.'; };

const HEAD = ['Points', 'Tips', 'Leave', 'Park auto', 'Park end'];
function robots(list, extra) {                              // list: [[team, class], ...]; extra: one more column [title, value of a team]
  return html`<div class="scroll"><table class="robots"><thead><tr><th>Robot${[...HEAD, ...(extra ? [extra[0]] : [])].map(h => html`<th>${h}`)}</thead><tbody>${list.map(([x, c]) => html`<tr class="${c || ''}"><td>${team(x.t, flags(x.t))}<td><b>${x.n ? '' : '~'}${Math.round(x.worth)}</b><td>${x.n ? (Math.max(0, x.hive) / 20).toFixed(1) : '–'}${x.odds.map(o => html`<td class="${o < .5 ? 'low' : ''}">${x.n ? Math.round(100 * o) + '%' : '–'}`)}${extra && html`<td>${extra[1](x)}`}</tr>`)}</tbody></table></div>${list.some(([x]) => !x.n) && html`<p class="fine">~ No match yet this season. This is a guess from past seasons.</p>`}`;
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
  return html`<li class="match ${!S.mine && has(m, S.team) ? 'mine' : ''}"><a class="no" href="#/match/${m.id}">${label(m)}<small>${m.played ? watched(m) ? '👁' : '' : start(m) ? clock(start(m), S.E.e.timezone) : ''}</small></a>${side('red', m.red, w === true)}${side('blue', m.blue, w === false)}
    <span class="res">${m.played ? html`<b>${m.red.tot}–${m.blue.tot}</b><small class="${w === null ? '' : right ? 'hit' : 'miss'}">${w === null ? 'tie' : right ? '✓ called it' : '✗ missed'}</small>` : html`<b class="${m.say.p > .5 ? 'r' : 'b'}">${pc(Math.max(m.say.p, 1 - m.say.p))}</b><small>${m.say.p > .5 ? 'red' : 'blue'} wins</small>`}</span></li>`;
}

// Who did the HIVE work? One tap for each alliance. Nobody publishes this, so only our app knows it.
const SHARE = [[1, 'All'], [.75, 'More'], [.5, 'Equal'], [.25, 'More'], [0, 'All']], seen = (m, c) => S.watch[S.E.ev]?.[m.id]?.[c], balls = (m, c) => counted(S.sheets, S.E.ev, m.id, m[c].ts), watched = m => ['red', 'blue'].every(c => (seen(m, c) ?? balls(m, c)) !== undefined);
const who = m => ['red', 'blue'].map(c => html`<div class="who ${c}"><b>${m[c].ts[0]}</b><b>${m[c].ts[1]}</b>${seen(m, c) === undefined && balls(m, c) !== undefined && html`<small>Counted: ${pc(balls(m, c))} of the balls by ${m[c].ts[0]}</small>`}<div role="group" aria-label="Who did more: ${m[c].ts[0]} or ${m[c].ts[1]}">${SHARE.map(([v, n], i) => html`<button data-do="work" data-m="${m.id}" data-c="${c}" data-v="${v}" aria-pressed="${seen(m, c) === v}" aria-label="${v === .5 ? 'Equal' : `${n} by ${m[c].ts[+(i > 2)]}`}">${n}</button>`)}</div></div>`);
function eyesCard() {                                       // the last matches that nobody of us has judged yet
  const { E } = S, L = E.list.filter(m => m.played), todo = L.slice(-6).filter(m => !watched(m)).slice(-2).reverse(), n = L.filter(watched).length; if (!todo.length) return '';
  return card('Who did the work?', html`${todo.map(m => html`<h3><a href="#/match/${m.id}">${label(m)}</a></h3>${who(m)}`)}<p class="fine">Pollen in the HIVE only. The public data knows just the sum of two robots. You see who did it, and rivals do not.</p>`, `${n} of ${L.length} matches judged`);
}

function matchPage(id) {
  const m = S.E?.list.find(m => m.id === id); if (!m) return html`<button class="backlink" data-do="back">${ICON.back} Back</button><p class="lead">This match is not in the event on the screen. Open Matches and choose one.</p>`;
  return html`<button class="backlink" data-do="back">${ICON.back} Back</button><h1>${label(m)}${m.played ? ` · ${m.red.tot}–${m.blue.tot}` : ''}</h1>${card(m.played ? 'What the app said before it' : 'Prediction', html`${duel(m)}${robots([...m.red.ts.map(t => [T(t), 'red']), ...m.blue.ts.map(t => [T(t), 'blue'])])}`)}
    ${card('Who did the work?', html`${who(m)}<p class="fine">Pollen in the HIVE only, without LEAVE and PARK. Tap the same button again to clear it. ${m.played ? 'The ratings change at once.' : 'It counts when the score is published.'} Two match sheets of one alliance give this number for free.</p>`, where())}
    ${card('Match sheets', html`<div class="four">${seats(m)}</div>`)}`;
}

// ---------------------------------------------------------------- the match sheet

const SEATS = ['Red 1', 'Red 2', 'Blue 1', 'Blue 2'], robotAt = (m, i) => [...m.red.ts, ...m.blue.ts][i], sheet = (m, t) => S.sheets[S.E.ev]?.[m.id]?.[t];
const seats = m => [0, 1, 2, 3].map(i => { const t = robotAt(m, i), s = sheet(m, t); return html`<a class="seat ${i < 2 ? 'r' : 'b'} ${s ? 'done' : ''}" href="#/sheet/${m.id}/${t}"><b>${t}</b><small>${s ? `${count(s).in} in of ${count(s).all}` : 'no sheet'}</small></a>`; });
function scout() {                                          // four scouts, four seats: the app leads each one from robot to robot
  const { E } = S, L = E.list; if (!L.length) return html`${practiceCard()}${card('Scouting starts with the schedule', html`<p>The schedule comes out at the event. Then each scout chooses a seat here and counts one robot a match.</p>`)}${roomCard()}`;
  const open = L.findIndex(m => !m.played), from = open < 0 ? L.length - 4 : open, cur = S.seat === null ? null : L.slice(Math.max(0, open)).find(m => !m.played && !sheet(m, robotAt(m, S.seat))), done = Object.values(S.sheets[E.ev] || {}).reduce((n, m) => n + Object.keys(m).length, 0);
  return html`${card('Your seat', html`<div class="chips">${SEATS.map((n, i) => html`<button data-do="seat" data-v="${i}" aria-pressed="${S.seat === i}">${n}${crew().some(([d, x]) => d !== S.dev && x.seat === i) ? html`<small> · taken</small>` : ''}</button>`)}</div>${cur ? html`<a class="go big" href="#/sheet/${cur.id}/${robotAt(cur, S.seat)}">Scout ${robotAt(cur, S.seat)} in ${label(cur)}</a>` : html`<p class="fine">${S.seat === null ? 'Four scouts, four seats. Each one follows the same seat in every match.' : 'No open match for this seat.'}</p>`}`, `${done} sheet${done === 1 ? '' : 's'}`)}
    ${practiceCard()}
    ${roomCard()}
    ${card('Matches', html`${L.slice(S.allSheets ? 0 : Math.max(0, from - 2), S.allSheets ? undefined : from + 5).map(m => html`<h3>${label(m)}${start(m) ? html` <small>${clock(start(m), E.e.timezone)}</small>` : ''}</h3><div class="four">${seats(m)}</div>`)}${!S.allSheets && L.length > 7 && html`<button data-do="allsheets">Show all ${L.length}</button>`}`)}`;
}

// ---------------------------------------------------------------- the team room

let room = null;
const crew = () => Object.entries(S.crew).filter(([, x]) => Date.now() - x.at < 432e5), where = () => room ? 'shared with your team room' : 'saved on this phone';
const roomLine = () => { if (!room) return ''; const w = room.waiting(); return room.ok === null ? 'Connecting…' : room.ok ? w ? `Sending ${w}…` : 'Live. Everything is shared.' : `No connection. ${w ? `${w} thing${w > 1 ? 's wait' : ' waits'} on this phone and` : 'New things'} will go out later.`; };
function roomCard() {
  if (!room) return card('Team room', html`<p>All phones of your team get the same sheets, notes and picks, live. One of you starts the room. The others open the invite link.</p><button class="go" data-do="newroom">Start a team room</button><form data-do="paste" class="line"><input name="link" placeholder="Or paste a link here" aria-label="Link from a teammate"><button>Add</button></form><p class="fine">No account. The data is sealed on your phone, so only people with the link can read it.</p>`);
  const n = crew().length; return card('Team room', html`<p id="room" role="status">${roomLine()}</p><div class="chips"><button class="go" data-do="invite">Invite a teammate</button><button data-do="share">Send as a link</button><button data-do="leave">Leave</button></div><form data-do="paste" class="line"><input name="link" placeholder="Paste a link here" aria-label="Link from a teammate"><button>Add</button></form><p class="fine">Everybody with the invite link can read and change everything. Give it to your team only. Was it given to a wrong person? Leave, start a new room and invite again.</p>`, `${n} phone${n === 1 ? '' : 's'} today`);
}
const sit = () => { if (!room) return; S.crew[S.dev] = { seat: S.seat, at: Date.now() }; keep('crew'); };
let push; const keep = k => { set(k, S[k]); if (room) { clearTimeout(push); push = setTimeout(() => room?.go(), 1500); } };     // save here, then tell the team

// every thing that we share has a name: s/event/match/team = sheet, w/event/match = who did the work, e/team = what we saw, n/team = note, t/event = picks, c/phone = seat, p/run = practice
function everything() {
  const M = new Map(), add = (k, v) => M.set(k, JSON.stringify(v));
  for (const [ev, L] of Object.entries(S.sheets)) for (const [id, R] of Object.entries(L)) for (const [t, x] of Object.entries(R)) add(`s/${ev}/${id}/${t}`, x);
  for (const [ev, L] of Object.entries(S.watch)) for (const [id, w] of Object.entries(L)) if (Object.keys(w).length) add(`w/${ev}/${id}`, w);
  for (const [t, x] of Object.entries(S.eyes)) add('e/' + t, x); for (const [t, x] of Object.entries(S.notes)) add('n/' + t, x); for (const [ev, L] of Object.entries(S.taken)) if (L.length) add('t/' + ev, L); if (S.crew[S.dev]) add('c/' + S.dev, S.crew[S.dev]); for (const [id, x] of Object.entries(S.runs)) if (id !== S.clock?.id) add('p/' + id, x);
  for (const [d, x] of Object.entries(S.crew)) if (d !== S.dev) add('c/' + d, x); return M;
}
const okEvent = ev => /^\w{1,20}$/.test(ev) && ev !== '__proto__', okNumber = n => /^\d{1,9}$/.test(n);
function put(key, v) {                                      // one thing from a teammate. v = null: they deleted it. Wrong things do nothing.
  const [kind, a, b, c] = key.split('/'), at = v && Number.isFinite(v.at) ? v.at : 0, or = (box, k, x) => { if (x) box[k] = x; else if (v === null) delete box[k]; };
  if (kind === 's' && okEvent(a) && okNumber(b) && okNumber(c)) or((S.sheets[a] ||= {})[b] ||= {}, c, clean(v));
  if (kind === 'w' && okEvent(a) && okNumber(b)) or(S.watch[a] ||= {}, b, v && Object.fromEntries(['red', 'blue'].filter(s => SHARE.some(([x]) => x === v[s])).map(s => [s, v[s]])));
  if (kind === 'e' && okNumber(a)) or(S.eyes, a, v && at && Number.isInteger(v.tips) && v.tips >= 0 && v.tips <= 8 && { tips: v.tips, at });
  if (kind === 'n' && okNumber(a)) or(S.notes, a, v && Array.isArray(v.tags) && typeof v.text === 'string' && { tags: TAGS.filter(g => v.tags.includes(g)), text: v.text.slice(0, 500), at });
  if (kind === 't' && okEvent(a)) or(S.taken, a, Array.isArray(v) && v.length <= 8 && v.every(p => Array.isArray(p) && p.length === 2 && p.every(Number.isInteger)) && v);
  if (kind === 'p' && P.okId(a) && a !== S.clock?.id) or(S.runs, a, P.clean(v));
  if (kind === 'c' && /^\w{8}$/.test(a) && a !== S.dev) or(S.crew, a, v && at && { seat: [0, 1, 2, 3].includes(v.seat) ? v.seat : null, at });
}
function enter(secret, state) {
  if (room) room.closed = true; if (!state) S.crew = {};
  room = new Room(state || { secret }, { all: everything, put, held: () => S.wrote, save: x => set('room', x), changed: news => {
    if (news) { for (const k of ['sheets', 'watch', 'eyes', 'notes', 'taken', 'crew', 'runs']) set(k, S[k]); S.odds = null; if (S.data && S.season) compute(); if (!S.wrote) draw(); }
    if (room?.double) { room.double = 0; note('Another phone counts this robot too. Only one sheet can win.'); }
    if ($('#room')) $('#room').textContent = roomLine(); } });
  set('room', room.state); sit(); room.go();
}
async function invite() {
  const link = `${location.origin}${location.pathname}?team=${S.team}${S.code || S.E ? `&event=${S.code || S.E.ev}` : ''}#/join/${room.state.secret}`;
  try { if (navigator.share) await navigator.share({ title: 'Waggle team room', url: link }); else { await navigator.clipboard.writeText(link); note('Invite link copied. Give it to your team only.'); } } catch { /* closed */ }
}
function join(secret) {                                     // ask first: from now on the room sees what is on this phone
  if (!isSecret(secret)) note('This link is broken.'); else if (room?.state.secret === secret) note('You are already in this room.');
  else if (confirm(`Join this team room? Everybody in it will see the sheets and notes of this phone. Only join if the link comes from your own team.${room ? ' You leave your old room.' : ''}`)) { enter(secret); note('You are in the team room.'); }
  window.history.replaceState(null, '', location.pathname + location.search + '#/scout'); draw();
}

function sheetPage(id, t) {
  const m = S.E?.list.find(m => m.id === id), i = m ? [0, 1, 2, 3].find(i => robotAt(m, i) === t) : undefined; if (i === undefined) return matchPage(-1);
  const s = sheet(m, t) || {}, at = `data-m="${id}" data-t="${t}"`, c = count(s), next = S.E.list[S.E.list.indexOf(m) + 1], raw = (k, v, on, n) => html`<button data-do="ask" data-k="${k}" data-v="${v}" aria-pressed="${on}">${n}</button>`;
  S.sheet = { m: id, t }; if (S.phaseOf !== id + '/' + t) { S.phaseOf = id + '/' + t; S.auto = !/[IM]/.test(s.log || ''); }
  return html`<button class="backlink" data-do="back">${ICON.back} Back</button><h1 class="who ${i < 2 ? 'red' : 'blue'}">${label(m)} · ${t} <small>${name(t)}</small></h1>
    ${card('Launches', html`<div class="phase">${[[true, 'Auto'], [false, 'Teleop']].map(([v, n]) => html`<button data-do="phase" data-v="${v ? 1 : ''}" aria-pressed="${S.auto === v}">${n}</button>`)}</div><div class="tap"><button class="in" data-do="tap" data-v="i"><b id="in">${S.auto ? c.autoIn : c.teleIn}</b>IN</button><button class="miss" data-do="tap" data-v="m"><b id="miss">${S.auto ? c.auto - c.autoIn : c.tele - c.teleIn}</b>MISS</button></div><div class="line"><p class="fine" id="sum">${tally(c)}</p><button data-do="untap">Undo</button></div>`, 'one tap for each ball')}
    ${card('After the match', html`${ASK.map(([k, q, o]) => html`<h3>${q}</h3><div class="chips">${o.map((n, v) => raw(k, v, s[k] === v, n))}</div>`)}${FOULS.map(([k, n]) => html`<div class="line step"><span>${n}</span><button data-do="foul" data-k="${k}" data-v="-1" aria-label="One less: ${n}">−</button><b>${s[k] || 0}</b><button data-do="foul" data-k="${k}" data-v="1" aria-label="One more: ${n}">+</button></div>`)}
      <h3>Note about ${t}</h3><textarea data-note="${t}" rows="2" maxlength="500" placeholder="What the numbers cannot say" aria-label="Note for team ${t}">${S.notes[t]?.text || ''}</textarea>`, room ? 'shared with your team, also offline' : 'saved at once, also offline')}
    ${next ? html`<a class="go big" href="#/sheet/${next.id}/${robotAt(next, i)}">Next: ${robotAt(next, i)} in ${label(next)}</a>` : ''}<button data-do="wipe">Delete this sheet</button>`;
}
const tally = c => `Auto ${c.autoIn} of ${c.auto}. Teleop ${c.teleIn} of ${c.tele}.${c.all ? ` ${pc(c.in / c.all)} in.` : ''}`;
function write(change) {                                    // change the open sheet and save it
  const { m, t } = S.sheet, e = (S.sheets[S.E.ev] ||= {})[m] ||= {}, s = e[t] ||= { log: '' }; change(s); s.at = Date.now(); S.wrote = `s/${S.E.ev}/${m}/${t}`; keep('sheets'); const c = count(s);
  if ($('#in')) { $('#in').textContent = S.auto ? c.autoIn : c.teleIn; $('#miss').textContent = S.auto ? c.auto - c.autoIn : c.tele - c.teleIn; $('#sum').textContent = tally(c); }     // no redraw: a second finger may be down
}

// ---------------------------------------------------------------- practice: our own robot

const mmss = s => `${Math.floor(Math.max(0, s) / 60)}:${String(Math.floor(Math.max(0, s) % 60)).padStart(2, '0')}`, one = x => x === null ? '–' : x.toFixed(1);
const keepRun = () => keep('runs');
function practiceCard() {
  if (!S.team) return ''; const L = P.ours(S.runs, S.team), t = L.length && P.trend(L).now;
  return card('Practice: our own robot', html`${L.length ? html`<p>${t.points !== null ? html`<b>${Math.round(t.points)} points</b> and <b>${one(t.tips)} TIPS</b> a run lately.` : `${L.length} run${L.length > 1 ? 's' : ''} so far.`}</p>` : html`<p>Scout yourself. The app has the match clock. You tap each ball. Then it says what costs you the most points.</p>`}<a class="go" href="#/practice">${L.length ? 'Open practice' : 'Start'}</a>`, L.length ? `${L.length} run${L.length > 1 ? 's' : ''}` : '');
}
function practice() {
  const L = P.ours(S.runs, S.team), t = P.trend(L), C = P.costs(L).slice(0, 5), top = Math.max(1, ...C.map(c => c[1] || 0)), h = P.honest(L), F = L.filter(r => r.mode === 'full').slice(0, 20).reverse(), was = (k, f, good) => { const a = t.now[k], b = t.before?.[k]; if (a === null) return ''; const d = b === null || b === undefined ? null : a - b; return html`<small class="${d && Math.sign(d) === good ? 'hit' : ''}">${d === null ? '' : f(b) === f(a) ? 'same as before' : `before: ${f(b)}`}</small>`; }, box = (n, k, f, good) => html`<div><small>${n}</small><b>${t.now[k] === null ? '–' : f(t.now[k])}</b>${was(k, f, good)}</div>`;
  return html`<button class="backlink" data-do="back">${ICON.back} Back</button><h1>Practice</h1><p class="lead">Team ${S.team}, alone on the field. One person drives, one person taps.</p>
    ${S.clock ? card('A run is going on', html`<a class="go big" href="#/run/${S.clock.id}">Back to the run</a>`) : card('New run', html`<div class="chips">${Object.entries(P.MODES).map(([k, [n]]) => html`<button data-do="mode" data-v="${k}" aria-pressed="${S.mode === k}">${n}</button>`)}</div><p class="fine">${P.MODES[S.mode][1]}. Press start together with the Driver Station.</p><button class="go wide" data-do="begin">Start the clock</button>`, room ? 'shared with your team room' : 'saved on this phone')}
    ${C.length ? card('Fix this first', html`<ul class="bars">${C.map(([w, p, why]) => html`<li><span>${w} <small>${why}</small></span><i style="width:${p ? Math.max(1, 62 * p / top) : 0}%"></i><b>${p ? `+${p.toFixed(1)}` : '?'}</b></li>`)}</ul><p class="fine">About so many points a match, from your last ${Math.min(10, L.filter(r => r.mode !== 'drill').length)} runs. One ball in = 2.5 points, because 8 POLLEN make one TIP. ?: the runs do not show the points yet.</p>`, 'points a match') : ''}
    ${L.length ? card('Your last runs', html`<div class="tiles">${box('Points', 'points', x => Math.round(x), 1)}${box('TIPS', 'tips', one, 1)}${box('Accuracy', 'hit', pc, 1)}${box('One cycle', 'cycle', x => Math.round(x) + ' s', -1)}${box('Ball to ball', 'gap', x => one(x) + ' s', -1)}${box('Auto works', 'auto', pc, 1)}</div><p class="fine">The last ${t.now.n} run${t.now.n === 1 ? '' : 's'}${t.before ? ` against the ${t.before.n} before` : ''}. Points and TIPS: full matches only. One cycle: from the first ball of a load to the first ball of the next.</p>${F.length > 1 ? runChart(F.map(r => ({ y: r.s.points, tip: `${date(r.at / 864e5)}, ${clock(r.at)}: ${r.s.points} points, ${r.s.tips} TIPS, ${r.s.in} of ${r.s.all} balls` }))) : ''}`) : ''}
    ${h ? card('Use it in the forecasts', html`<p>Your last ${h.n} full runs have <b>${h.tips} TIPS</b> on average.${S.eyes[S.team] ? ` The forecasts use ${S.eyes[S.team].tips} from ${date(S.eyes[S.team].at / 864e5)}.` : ''}</p><button data-do="honest">Use ${h.tips} TIPS for our robot</button><p class="fine">Then every prediction of your matches knows how good you are today. Practice alone is easier than a match with 4 robots.</p>`) : ''}
    ${L.length ? card('All runs', html`<ul class="plain runs">${L.slice(0, S.allRuns ? undefined : 12).map(r => html`<li><a href="#/run/${r.id}"><b>${date(r.at / 864e5)}, ${clock(r.at)}</b></a> <span>${P.MODES[r.mode][0]}${r.who ? ` · ${r.who}` : ''}</span><small>${r.mode === 'drill' ? '' : `${r.s.points} points · `}${r.s.in} of ${r.s.all}${r.wrong ? ' · ' + r.wrong.map(i => P.WRONG[i]).join(', ') : ''}</small></li>`)}</ul>${L.length > 12 && !S.allRuns ? html`<button data-do="allruns">Show all ${L.length}</button>` : ''}`, `${L.length}`) : ''}`;
}
function runPage(id) {
  const r = S.runs[id], on = S.clock?.id === id, s = P.stats(r), f = on ? P.phase(r.mode, (Date.now() - r.at) / 1e3) : null, late = r.mode !== 'drill' && r.mode !== 'auto', auto = r.mode === 'full' || r.mode === 'auto';
  return html`<button class="backlink" data-do="back">${ICON.back} Back</button>${on ? '' : html`<h1>${P.MODES[r.mode][0]} <small>${date(r.at / 864e5)}, ${clock(r.at)}</small></h1>`}
    ${on ? html`<section class="card run ${f.auto ? 'auto' : ''}" id="runbox"><header><h2 id="phase">${f.name}</h2><b id="left" role="timer">${mmss(f.left)}</b></header><div class="tap"><button class="in" data-do="rtap" data-v="i"><b id="rin">${s.in}</b>IN</button><button class="miss" data-do="rtap" data-v="m"><b id="rmiss">${s.all - s.in}</b>MISS</button></div><button class="tipped" data-do="rtap" data-v="t">HIVE TIP <b id="rtip">${s.tips}</b></button><div class="line"><button data-do="runtap">Undo</button><button data-do="stoprun">Stop the run</button></div></section>` : ''}
    ${on ? '' : html`${card('Result', html`<div class="tiles">${r.mode === 'drill' ? '' : html`<div><small>Points</small><b>${s.points}</b></div>`}<div><small>TIPS</small><b>${s.tips}</b><small>${auto ? `${s.autoTips} in auto` : ''}</small></div><div><small>Balls in</small><b>${s.in}</b><small>of ${s.all}</small></div><div><small>Accuracy</small><b>${s.hit === null ? '–' : pc(s.hit)}</b></div><div><small>One cycle</small><b>${s.cycle === null ? '–' : Math.round(s.cycle) + ' s'}</b><small>${s.loads} load${s.loads === 1 ? '' : 's'}</small></div><div><small>Ball to ball</small><b>${s.gap === null ? '–' : one(s.gap) + ' s'}</b></div></div><button data-do="runtap">Delete the last tap</button>`)}
    ${card('What happened', html`${P.DID.filter(([k]) => k === 'parkE' ? late : auto).map(([k, q]) => html`<h3>${q}</h3><div class="chips">${P.YES.map((n, v) => [v, n]).reverse().map(([v, n]) => html`<button data-do="did" data-k="${k}" data-v="${v}" aria-pressed="${r[k] === v}">${n}</button>`)}</div>`)}<h3>What gave trouble?</h3><div class="chips">${P.WRONG.map((n, i) => html`<button data-do="wrong" data-v="${i}" aria-pressed="${!!r.wrong?.includes(i)}">${n}</button>`)}</div><h3>Driver</h3><input data-run="who" maxlength="20" value="${r.who || ''}" placeholder="Name" aria-label="Driver"><h3>Note</h3><textarea data-run="text" rows="2" maxlength="300" placeholder="Build number, battery, what you changed" aria-label="Note about this run">${r.text || ''}</textarea>`, 'saved at once')}
    <a class="go big" href="#/practice">Done</a><button data-do="delrun">Delete this run</button>`}`;
}
function counts(id) { const s = P.stats(S.runs[id]); if (!$('#rin')) return draw(); $('#rin').textContent = s.in; $('#rmiss').textContent = s.all - s.in; $('#rtip').textContent = s.tips; }
let horn, tick; const beep = (hz, t = .25) => { try { const o = horn.createOscillator(), g = horn.createGain(); o.frequency.value = hz; g.gain.value = .25; o.connect(g).connect(horn.destination); o.start(); o.stop(horn.currentTime + t); } catch { /* no sound */ } };
function begin() {
  if (S.clock) return; try { horn ||= new AudioContext(); horn.resume(); } catch { /* no sound */ } const at = Date.now(), id = P.newId(at, S.dev);
  S.runs[id] = { team: S.team, mode: S.mode, at, log: '', when: '', ...(S.who && { who: S.who }) }; set('runs', S.runs); S.clock = { id, name: P.phase(S.mode, 0).name }; set('clock', S.clock); beep(880); location.hash = '#/run/' + id; watchRun();
}
function rtap(v) { const { id } = S.clock || {}; if (!id) return; P.tap(S.runs[id], v, (Date.now() - S.runs[id].at) / 1e3); set('runs', S.runs); counts(id); navigator.vibrate?.(v === 't' ? 40 : 12); }
function stopClock() { clearInterval(tick); S.clock = null; set('clock', null); }
function stopRun() { const id = S.clock?.id; if (!id) return; stopClock(); keep('runs'); if (route()[0] === 'run') draw(); else location.hash = '#/run/' + id; }
function watchRun() {                                       // the clock: it also goes on after a reload, and it stops the run by itself 6 s after the end
  clearInterval(tick); if (!S.clock) return; if (!S.runs[S.clock.id]) return stopClock();
  tick = setInterval(() => { const { id, name } = S.clock, r = S.runs[id], s = (Date.now() - r.at) / 1e3, f = P.phase(r.mode, s); if (f.name !== name) { S.clock.name = f.name; set('clock', S.clock); beep(f.over ? 330 : 880, f.over ? .9 : .25); navigator.vibrate?.(200); $('#runbox')?.classList.toggle('auto', f.auto); }
    if ($('#left') && route()[1] === id) { $('#left').textContent = mmss(f.over ? 0 : r.mode === 'drill' ? s : Math.ceil(f.left)); $('#phase').textContent = f.name; } if (f.over && s > (P.LEN[r.mode][2] || 252) + 6) stopRun(); }, 200);
}

function ours(t) {                                          // the sheets of one robot, for its page
  const s = summary(S.sheets, t); if (!s) return ''; const x = (n, v, m) => v === null ? '' : html`<div><small>${n}</small><b>${v}</b>${m && html`<small>${m}</small>`}</div>`;
  return card('Our match sheets', html`<div class="tiles">${x('Balls in', s.in.toFixed(1), 'a match')}${x('Accuracy', s.hit === null ? null : pc(s.hit))}${x('In auto', s.autoIn.toFixed(1), 'a match')}${x('Auto works', s.auto === null ? null : pc(s.auto))}${x('Broke down', s.broke, `of ${s.n}`)}${x('Driving', s.drive === null ? null : s.drive.toFixed(1), 'of 5')}${x('Fouls', s.fouls.toFixed(1), 'a match')}</div><p class="fine">${[s.kind && `Launches: ${s.kind}.`, s.flower && `FLOWER: ${s.flower}.`, s.role && `Role: ${s.role}.`].filter(Boolean).join(' ')}</p>`, `${s.n} match${s.n > 1 ? 'es' : ''}`);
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
  if (live() && !E.playoffs.full) out.push(eyesCard());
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
  if (me && E.carry) {
    const have = E.lines.get(S.team)?.length || 0, meets = (S.meets?.list || []).filter(m => m.start >= isoDay() && day(m.start) < E.start).sort((a, b) => (b.leagueCode === E.e.leagueCode) - (a.leagueCode === E.e.leagueCode) || (a.start < b.start ? -1 : 1)), mine = m => m.leagueCode === E.e.leagueCode;
    const been = S.me?.events.filter(x => x.event.type === 'LeagueMeet' && x.event.hasMatches).length, per = been ? Math.max(5, Math.min(6, Math.round(have / been))) : 5, steps = [0, 1, 2, 3, 4], L = E.fill.length ? slowly('steps', steps.map(k => () => E.plan(S.team, k * per))) : null;
    if (E.fill.length) out.push(card(`You have ${have} league match${have === 1 ? '' : 'es'}`, html`<p class="big"><b>Play more League Meets.</b> Only your best ${TOP} matches count${have < TOP ? ', and each missing one is a zero' : ''}. The others get about ${E.usual} matches to choose from.</p>
      <table class="versus"><thead><tr><th>More meets<th>Likely rank<th>Lead<th>Win event</thead><tbody>${steps.map(k => { const f = L?.[k]; return html`<tr><th>${k || 'None'}<small>${have + k * per} matches</small><td><b>${f ? `${f.low}–${f.high}` : '…'}</b><td><b>${f ? pc(f.lead) : '…'}</b><td><b>${f ? pc(f.win) : '…'}</b></tr>`; })}</tbody></table>
      ${meets.length ? html`<h3>League Meets before the tournament</h3><ul class="plain">${meets.slice(0, S.allMeets ? 99 : 6).map(m => html`<li><b>${date(day(m.start), 1)}</b> <span>${m.name}${mine(m) ? html` <i class="flag">your league</i>` : ''}</span><small>${m.location.city}</small></li>`)}</ul>${meets.length > 6 && !S.allMeets ? html`<button data-do="meets">Show all ${meets.length}</button>` : ''}<p class="fine">The rules count matches of any League Meet, also in other leagues. Ask the host for a place.</p>` : ''}`));
  }
  if (me && E.field) out.push(outlook(me), improve(me));
  const top = [...E.teams.values()].sort((a, b) => b.worth - a.worth).slice(0, 8);
  out.push(card('Strongest robots', robots(top.map(x => [x])), `${E.teams.size} teams`));
  return html`<p class="lead">${LEVELS[E.e.type] || 'Event'}${days > 0 ? ` in ${days} day${days > 1 ? 's' : ''}` : ''}. The schedule is not out yet.${E.fill.length ? ` The forecast expects that every team ends with about ${E.usual} league matches, like last season.` : ''}</p>${out}`;
}

function improve(me) {
  const { E } = S, a = forSeason(me, [...E.teams.values()]); if (!a.list.length) return ''; const max = Math.max(...a.list.map(x => x.gain)), big = E.withPlayoffs && !E.qualsDone;
  const ifs = [['Your robot today', 0], ['Always LEAVE and PARK', 0, [1, 1, 1]], ['One more HIVE TIP', 20], ['Both', 20, [1, 1, 1]], ['Two more HIVE TIPS, LEAVE and PARK', 40, [1, 1, 1]]]; const got = big && slowly('ifs', ifs.map(([, h, o]) => () => E.what(S.team, h, o)));
  return card('What to improve first', html`<ul class="bars">${a.list.map(x => html`<li><span>${x.tip ? 'One more HIVE TIP' : `Always ${x.what}`}${x.from !== undefined ? html` <small>now ${pc(x.from)}</small>` : ''}</span><i style="width:${Math.max(1, 62 * x.gain / max)}%"></i><b>${sign(x.gain, 2)}</b></li>`)}</ul>
    ${big && html`<h3>What it does to this event</h3><table class="ifs"><thead><tr><th><th>Lead<th>Win event</thead><tbody>${ifs.map(([n], i) => html`<tr><td>${n}<td><b>${got ? pc(got[i].lead) : '…'}</b><td><b>${got ? pc(got[i].win) : '…'}</b></tr>`)}</tbody></table>`}`, 'ranking points a match');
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
    else if (o.by.length) out.push(card('Who can pick you', invited(o, f), `${pc(o.any)} to be picked`));
    else out.push(card('Who can pick you', html`<p>Nobody, most likely. Show a strong match before the selection, and talk to the captains.</p>`, `${pc(o.any)} to be picked`));
  }
  if (E.qualsDone && k < E.n) { const free = order.filter(i => !gone.has(i) && i !== lead); out.push(card('Still free', html`<table class="list"><thead><tr><th>Rank<th>Team<th>Points<th></thead><tbody>${free.map(i => { const t = T(f.teams[i]); return html`<tr class="${t.t === S.team ? 'mine' : ''}"><td class="n">${t.row.rank}<td>${team(t.t, flags(t.t))}<td>${Math.round(t.worth)}<td><button data-do="take" data-t="${t.t}">Taken</button></tr>`; })}</tbody></table>`)); }
  return out;
}

function odds(f, order, done, my, E) {                      // our role in the selection, and what each partner is worth
  const a = answers({ field: f, order, done, me: my }), gone = new Set(done.flat()), bad = i => S.notes[f.teams[i]]?.tags?.includes('Do not pick'), options = order.filter(i => i !== my && !gone.has(i) && !bad(i)).sort((a, b) => f.worth[b] - f.worth[a]).slice(0, 12);
  return { ...a, list: a.lead > .5 ? pickOdds({ field: f, order, done, lead: my, options, runs: 400, seed: 3 }).filter(x => x.free > .02) : [] };
}

function invited(o, f) {                                    // yes or no to each captain. Rule T702: after a no, nobody else can ask us, but we can still lead.
  const small = Math.max(o.no.win, ...o.by.map(x => x.win)) < .03, v = x => small ? x.points : 100 * x.win, near = small ? 1 : 3, best = [...o.by].sort((a, b) => v(b) - v(a))[0], sure = o.by.filter(x => v(x) > v(o.no) + near), no = o.by.filter(x => v(x) < v(o.no) - near);
  return html`<p class="plan">${best && v(best) > v(o.no) + near ? `Talk to ${f.teams[best.i]} first. ` : ''}${!no.length ? 'Say yes to every captain here.' : !sure.length ? 'Say no and lead your own alliance.' : `Say no to ${no.map(x => f.teams[x.i]).join(', ')}.`}</p>
    <table class="list"><thead><tr><th>If you say yes to<th>Asks you<th>Win event<th>Adv. points</thead><tbody>${o.by.map(x => html`<tr><td>${team(f.teams[x.i], flags(f.teams[x.i]))}<td>${pc(x.p)}<td><b>${pc(x.win)}</b><td>${x.points.toFixed(1)}</tr>`)}<tr class="mine"><td><b>No to everybody</b><small>${pc(o.no.lead)} to lead yourself</small><td>–<td><b>${pc(o.no.win)}</b><td>${o.no.points.toFixed(1)}</tr></tbody></table>
    <p class="fine">After one no, no other captain can pick you (rule T702). You can only lead your own alliance, if your turn comes.</p>`;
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
    ${ours(t)}
    ${x && card('What we saw', html`<p>HIVE TIPS in one practice match, alone on the field. 0 = broken.</p><div class="chips">${[0, 1, 2, 3, 4, 5, 6, 7, 8].map(k => html`<button data-do="eye" data-t="${t}" data-v="${k}" aria-pressed="${S.eyes[t]?.tips === k}">${k}</button>`)}</div><p class="fine">${S.eyes[t] ? `You saw this on ${date(S.eyes[t].at / 864e5)}. All your forecasts use it. Tap it again to clear it.` : 'It changes all your forecasts. Later matches count more. Be honest: the best practice run is not the average match.'}</p>`, where())}
    ${card('Notes', html`<div class="chips">${TAGS.map(g => html`<button data-do="tag" data-t="${t}" data-v="${g}" aria-pressed="${n.tags.includes(g)}">${g}</button>`)}</div><textarea data-note="${t}" rows="3" maxlength="500" placeholder="What the data cannot see" aria-label="Note for team ${t}">${n.text}</textarea>`, where())}
    ${past.length ? card('Matches this season', html`<ul class="matches">${past.slice(0, 40).map(m => { const s = m.teams.find(q => q.teamNumber === t).alliance.toLowerCase(), o = s === 'red' ? 'blue' : 'red', a = m.scores[s].totalPoints, b = m.scores[o].totalPoints; return html`<li class="match past"><span class="no">${m.tournamentLevel === 'Quals' ? 'Q' + m.matchNum : 'P' + m.series}</span><span class="al ${s} won">${m.teams.filter(q => q.alliance.toLowerCase() === s).map(q => html`<b class="${q.teamNumber === t ? 'me' : ''}">${q.teamNumber}</b>`)}</span><span class="grow">${m.event.name}</span><span class="res"><b>${a}–${b}</b><small>${a > b ? 'won' : a < b ? 'lost' : 'tie'}</small></span></li>`; })}</ul>`) : ''}`;
}
const E_new = (x, h) => x.n && (!h.length || S.E.now > h.at(-1).day + .9) && S.E.played;

function about() {
  const p = S.season.d.proof, x = v => (100 * v).toFixed(1) + '%';
  return html`<button class="backlink" data-do="back">${ICON.back} Back</button><h1>How good is it?</h1>
    ${card('Tested on matches it had never seen', html`<div class="tiles"><div><small>Waggle</small><b>${x(p.right)}</b><small>right</small></div><div><small>OPR</small><b>${x(p.opr.right)}</b><small>right</small></div><div><small>They disagree in</small><b>${p.disagree}</b><small>matches</small></div><div><small>Then Waggle is right in</small><b>${pc(p.won / p.disagree)}</b></div></div><p class="fine">All ${p.matches.toLocaleString('en')} matches in the world from ${date(day(p.from))} to ${date(day(S.season.d.made))}. Both used only what was known before each match. OPR is the number that most FTC sites show.</p>`)}
    ${card('Does 80% mean 80%?', html`${honesty(p.buckets)}<p class="fine">Left: how often the favourite won, in %. Bottom: what the app said. A dot on the dashed line is honest.</p>`)}
    ${card('How it works', html`<ul class="dots"><li>Results come from FTCScout. LEAVE and PARK are known for each robot. The other points are split between the partners.</li><li>A strong robot counts about 1.5 times, its weak partner about 0.5 times. They share the same pollen. OPR does not know this.</li><li>The last three seasons give the first guess. Two partners that fit well together get a bonus.</li><li>The app plays the rest of the event 1,000 times. The picks of the captains follow 1,046 real picks of this season.</li><li>It cannot see a broken robot, a new gripper or a good driver. You can.</li></ul>`)}
    ${card('What your eyes add', html`<p>Even a perfect rating of every robot would call only 81 to 84% right. The public data is nearly used up. The rest is in the gym.</p><ul class="dots"><li>Count the balls in Scout, or tap who did the work after each match. In a simulation of 279 events this makes 77% into 79% for the later quals. The points you lose with a wrong partner fall by half.</li><li>Sloppy sheets do harm. With random sheets the app got clearly worse. Count well or do not count.</li><li>Open a team and tap what you saw at practice or in the pit.</li><li>It stays with your team. The team room in Scout shares it live and sealed. Do not give the link to rivals.</li></ul>`, 'simulated, not measured yet')}
    <p class="fine">Data: FTCScout.org. Not made or approved by FIRST. Ratings include every event until ${date(S.season.d.upto)}.</p>`;
}

function hello() {
  return html`<div class="hello">${logo}<h1>Waggle</h1><p>The scout that needs no scouts. Type your team number. It finds your event, predicts every match and tells you who to pick.</p><form data-do="team"><input name="team" inputmode="numeric" pattern="[0-9]*" placeholder="Team number" aria-label="Team number" required><button class="go">Start</button></form>${S.error && html`<p class="fine">${S.error.text}</p>`}<p class="fine"><a href="#/about">How good is it?</a></p></div>`;
}

// ---------------------------------------------------------------- frame

const TABS = { now: ['Now', now], scout: ['Scout', scout], rank: ['Rank', rank], picks: ['Picks', picks], matches: ['Matches', matchList], teams: ['Teams', teams] };
const route = () => location.hash.slice(2).split('/');

function draw() {
  if (!S.season) return; const [a, b, c] = route(), tab = TABS[a] ? a : ['sheet', 'practice', 'run'].includes(a) ? 'scout' : 'now', typing = document.activeElement?.matches('textarea,input:not([type=range])'); if ((typing || a === 'run' && S.clock?.id === b) && S.drawn === location.hash) return pill();      // somebody types or counts: do not touch the screen
  const body = a === 'about' ? about() : a === 'practice' && S.team ? practice() : a === 'run' && S.runs[b] ? runPage(b) : a === 'team' && +b ? teamPage(+b) : a === 'match' && S.E ? matchPage(+b) : a === 'sheet' && S.E ? sheetPage(+b, +c) : !S.team && !S.code ? hello() : S.E ? TABS[tab][1]() : S.error ? html`<div class="hello"><h1>Hm.</h1><p>${S.error.text}</p>${S.error.soft && html`<button data-do="refresh">Try again</button>`} <button data-do="menu">Choose a team or event</button></div>` : html`<div class="hello wait">${logo}<p>${S.slow ? 'FTCScout is slow right now. Still trying…' : 'Asking FTCScout…'}</p></div>`;
  const y = scrollY, same = S.drawn === location.hash; $('#view').innerHTML = html`${body}`; S.drawn = location.hash; scrollTo(0, same ? y : 0);
  $('#event').innerHTML = html`<span>${S.E ? S.E.e.name : 'Waggle'}</span>${ICON.down}`; pill();
  $('nav').hidden = !S.E; $('nav').innerHTML = html`${Object.entries(TABS).map(([k, [n]]) => html`<a href="#/${k}" ${k === tab && a !== 'team' && a !== 'about' && a !== 'match' ? html`aria-current="page"` : ''}>${ICON[k]}<span>${n}</span></a>`)}`;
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
    <ul class="plain pick"><li><button data-do="share">Send what we saw to a teammate<small>sheets, notes and what we saw</small></button></li>${S.team ? html`<li><button data-do="practice">Practice: scout our own robot<small>clock, balls, TIPS and what to fix first</small></button></li>` : ''}<li><button data-do="learn">Update all ratings<small>now from ${date(S.season.d.upto)}</small></button></li><li><button data-do="about">How good is it?</button></li><li><button data-do="change">Change my team<small>${S.team || ''}</small></button></li></ul>`}`;
  if (!$('#menu').open) $('#menu').showModal();
}

const DO = {
  practice: () => { $('#menu').close(); location.hash = '#/practice'; }, mode: v => { S.mode = v; draw(); }, begin: () => begin(), stoprun: () => stopRun(), rtap: v => rtap(v), runtap: () => { const id = S.clock?.id || route()[1]; P.untap(S.runs[id]); set('runs', S.runs); counts(id); },
  did: (v, el) => { const r = S.runs[route()[1]], k = el.dataset.k; if (r[k] === +v) delete r[k]; else r[k] = +v; keepRun(route()[1]); draw(); }, wrong: v => { const r = S.runs[route()[1]], w = r.wrong || []; r.wrong = w.includes(+v) ? w.filter(x => x !== +v) : [...w, +v].sort((a, b) => a - b); if (!r.wrong.length) delete r.wrong; keepRun(route()[1]); draw(); },
  delrun: () => { const id = route()[1]; if (!confirm('Delete this run?')) return; if (S.clock?.id === id) stopClock(); delete S.runs[id]; keep('runs'); location.hash = '#/practice'; }, honest: () => { const h = P.honest(P.ours(S.runs, S.team)); if (!h) return; S.eyes[S.team] = { tips: h.tips, at: Date.now() }; keep('eyes'); if (S.data) compute(); draw(); note('Your forecasts use it now.'); }, allruns: () => { S.allRuns = true; draw(); },
  seat: v => { S.seat = S.seat === +v ? null : +v; set('seat', S.seat); sit(); draw(); }, invite: () => invite(), newroom: () => { enter(newSecret()); draw(); invite(); },
  leave: () => { if (!confirm('Leave the team room? Your sheets stay on this phone, but nothing goes to the team any more.')) return; room.closed = true; room = null; set('room', null); S.crew = {}; set('crew', {}); draw(); }, allsheets: () => { S.allSheets = true; draw(); }, phase: v => { S.auto = !!v; draw(); },
  tap: v => { write(s => { s.log = (s.log + (S.auto ? v : v.toUpperCase())).slice(0, 400); }); navigator.vibrate?.(12); }, untap: () => write(s => { s.log = s.log.slice(0, -1); }),
  ask: (v, el) => { const k = el.dataset.k; write(s => { if (s[k] === +v) delete s[k]; else s[k] = +v; }); draw(); }, foul: (v, el) => { const k = el.dataset.k; write(s => { s[k] = Math.max(0, (s[k] || 0) + +v); }); draw(); },
  wipe: () => { const { m, t } = S.sheet; if (!sheet({ id: m }, t) || !confirm(`Delete the sheet of ${t}?`)) return; delete S.sheets[S.E.ev][m][t]; keep('sheets'); S.phaseOf = null; draw(); },
  menu: () => menu(), close: () => $('#menu').close(), refresh: async () => { room?.go(); S.at = null; S.error = null; S.key = null; if (await refresh(false, true)) note(S.status === 'ok' ? 'Up to date.' : 'No answer from FTCScout. This is the saved copy.'); }, back: () => history_back(), about: () => { $('#menu').close(); location.hash = '#/about'; }, learn: () => { $('#menu').close(); note('Looking for new events…'); learn(true); },
  event: v => { $('#menu').close(); S.code = v; S.at = null; S.key = null; S.E = null; S.status = 'load'; address(); draw(); refresh(); }, open: v => { $('#menu').close(); location.hash = '#/team/' + v; },
  change: () => { $('#menu').close(); S.team = 0; S.code = null; S.E = null; S.me = null; S.at = null; S.key = null; set('team', 0); address(); draw(); }, mine: v => { S.mine = !!v; draw(); }, sort: v => { S.sort = v; draw(); },
  take: (v, el) => { const E = S.E, f = E.field, L = S.taken[E.ev] ||= [], gone = new Set(L.flat()), lead = E.rank.map(r => r.t).find(t => !gone.has(t)); L.push([lead, +el.dataset.t]); keep('taken'); compute(); }, undo: () => { S.taken[S.E.ev].pop(); keep('taken'); compute(); },
  tag: (v, el) => { const n = S.notes[el.dataset.t] ||= { tags: [], text: '' }; n.tags = n.tags.includes(v) ? n.tags.filter(x => x !== v) : [...n.tags, v]; keepNote(el.dataset.t); S.odds = null; draw(); },
  work: (v, el) => { const { m, c } = el.dataset, w = (S.watch[S.E.ev] ||= {})[m] ||= {}; if (w[c] === +v) delete w[c]; else w[c] = +v; keep('watch'); compute(); draw(); }, meets: () => { S.allMeets = true; draw(); },
  eye: (v, el) => { const t = el.dataset.t; if (S.eyes[t]?.tips === +v) delete S.eyes[t]; else S.eyes[t] = { tips: +v, at: Date.now() }; keep('eyes'); compute(); draw(); },
  share: async () => {
    const ev = S.E?.ev, here = x => ev && x[ev] ? { [ev]: x[ev] } : {}, link = `${location.origin}${location.pathname}#/notes/${await pack({ notes: S.notes, watch: here(S.watch), eyes: S.eyes, sheets: here(S.sheets) })}`;
    try { if (navigator.share) await navigator.share({ title: 'Waggle: what we saw', url: link }); else { await navigator.clipboard.writeText(link); note('Link copied. Send it to your team.'); } } catch { /* closed */ }
  },
};
const address = () => window.history.replaceState(null, '', location.pathname + (S.code ? `?${S.team ? `team=${S.team}&` : ''}event=${S.code}` : '') + '#/now');      // reload and share keep the event
const history_back = () => S.inside ? window.history.back() : location.hash = '#/now';
const keepNote = t => { const n = S.notes[t]; n.at = Date.now(); if (!n.tags.length && !n.text.trim()) delete S.notes[t]; keep('notes'); };

// What we saw, as text for a link. It is behind the #, so no server ever gets it. z = packed small.
const through = async (u, T) => new Uint8Array(await new Response(new Blob([u]).stream().pipeThrough(T)).arrayBuffer());
async function pack(x) { const u = new TextEncoder().encode(JSON.stringify(x)); try { return 'z.' + b64(await through(u, new CompressionStream('deflate-raw'))); } catch { return b64(u); } }
async function unpack(s) { return JSON.parse(new TextDecoder().decode(s.startsWith('z.') ? await through(un64(s.slice(2)), new DecompressionStream('deflate-raw')) : un64(s))); }

async function readNotes(code) {                            // a link from a teammate: the newest of each thing wins
  try {
    const x = await unpack(code), { notes, watch = {}, eyes = {}, sheets = {} } = x.notes ? x : { notes: x }, ok = ev => /^\w{1,20}$/.test(ev) && ev !== '__proto__'; let k = 0;
    for (const [t, n] of Object.entries(notes)) if (+t && Array.isArray(n.tags) && typeof n.text === 'string' && !(S.notes[t]?.at >= n.at)) { S.notes[t] = { tags: n.tags.filter(g => TAGS.includes(g)), text: n.text.slice(0, 500), at: +n.at || 0 }; k++; }
    for (const [t, n] of Object.entries(eyes)) if (+t && Number.isInteger(n.tips) && n.tips >= 0 && n.tips <= 8 && n.at > (S.eyes[t]?.at || 0)) { S.eyes[t] = { tips: n.tips, at: +n.at }; k++; }
    for (const [ev, L] of Object.entries(watch)) if (ok(ev)) for (const [id, w] of Object.entries(L)) for (const c of ['red', 'blue']) if (+id && SHARE.some(([v]) => v === w[c])) { const o = (S.watch[ev] ||= {})[+id] ||= {}; if (o[c] === undefined) { o[c] = w[c]; k++; } }      // our own judgement stays
    for (const [ev, L] of Object.entries(sheets)) if (ok(ev)) for (const [id, M] of Object.entries(L)) for (const [t, x] of Object.entries(M)) { const s = +id && +t && clean(x); if (s && s.at > (S.sheets[ev]?.[id]?.[t]?.at || 0)) { ((S.sheets[ev] ||= {})[+id] ||= {})[+t] = s; k++; } }
    for (const n of ['notes', 'watch', 'eyes', 'sheets']) keep(n); note(k ? `${k} new thing${k > 1 ? 's' : ''} from your teammate.` : 'Nothing new in this link.');
  } catch { note('This link is broken.'); }
  window.history.replaceState(null, '', location.pathname + location.search + '#/teams'); if (S.data && S.season) compute(); draw();
}

addEventListener('click', e => { const b = e.target.closest('[data-do]'); if (b && b.tagName !== 'FORM' && b.tagName !== 'INPUT') DO[b.dataset.do]?.(b.dataset.v, b); });
addEventListener('submit', async e => { e.preventDefault(); const f = e.target, d = new FormData(f); if (f.dataset.do === 'paste') { const x = String(d.get('link')).match(/#\/(notes|join)\/([\w.-]+)/); document.activeElement.blur(); if (x) x[1] === 'join' ? join(x[2]) : readNotes(x[2]); else note('This is not a Waggle link.'); } else if (f.dataset.do === 'try') { S.what = [0, 1, 2, 3].map(i => +d.get('t' + i)); document.activeElement.blur(); draw(); } else if (f.dataset.do === 'team') { S.team = +d.get('team') || 0; set('team', S.team); S.error = null; S.status = 'load'; document.activeElement.blur(); address(); draw(); refresh(); } else { const q = String(d.get('q')).trim(); if (/^\d+$/.test(q)) return DO.open(q); if (q) try { const { data } = await answer('find' + q.toLowerCase(), Q.find(q), 3600); menu(sift(data, q)); } catch { note('No internet.'); } } });
addEventListener('input', e => { const t = e.target.dataset.note, R = e.target.dataset.run; if (R) { S.runs[route()[1]][R] = e.target.value; if (R === 'who') set('who', S.who = e.target.value.trim()); keepRun(route()[1]); } else if (t) { (S.notes[t] ||= { tags: [], text: '' }).text = e.target.value; keepNote(t); } else if (e.target.dataset.do === 'at') e.target.nextElementSibling.textContent = `${e.target.value} of ${S.E.total}`; });
addEventListener('change', e => { if (e.target.dataset.do !== 'at') return; const v = +e.target.value; S.at = v >= S.E.total ? null : v; compute(); $('[data-do=at]')?.focus({ preventScroll: true }); });
addEventListener('hashchange', () => { S.inside = true; const [a, b] = route(); if (a === 'notes') return readNotes(b); if (a === 'join') return join(b); S.wrote = null; if (a !== 'sheet' && a !== 'run' && S.data && S.E) compute(); draw(); if (a === 'sheet' || a === 'run') navigator.wakeLock?.request('screen').catch(() => {}); });
$('#menu').addEventListener('click', e => { if (e.target.id === 'menu' && e.clientY < e.target.getBoundingClientRect().top) e.target.close(); });
addEventListener('online', () => { refresh(); room?.go(); }); addEventListener('offline', () => { S.status = 'off'; pill(); });
document.addEventListener('visibilitychange', () => { if (!document.hidden) refresh(); room?.go(); });
let beat = 0; setInterval(() => { if (room && !document.hidden && (beat++ % 6 === 0 || live() || crew().length > 1)) room.go(); }, 10000);
setInterval(() => { if (document.hidden) return; if (live()) refresh(); else pill(); }, 30000);

(async () => {
  tips(); draw(); const [file, own] = await Promise.all([fetch('data/season.json').then(r => r.json()), recall('season')]);
  S.season = new Season(own && own.data.season === SEASON && own.data.v === file.v && own.data.upto > file.upto ? own.data : file); if (route()[0] === 'notes') readNotes(route()[1]);
  const saved = get('room', null); if (saved?.secret) enter(saved.secret, saved); if (route()[0] === 'join') join(route()[1]);
  watchRun(); draw(); await refresh(true); await refresh(); learn();
  if ('serviceWorker' in navigator && isSecureContext) navigator.serviceWorker.register('sw.js').catch(() => {});
})();
