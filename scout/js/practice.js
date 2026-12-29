// Self scouting: our own robot at practice. runs = { id: run }.
// run = { team, mode, at (start, ms), log, when, and the answers below as numbers }. log has one letter for each tap: i = in, m = miss, t = HIVE TIP, small in auto, big in teleop.
// when has two letters for each tap: the time since the start in steps of 0.2 s, so that a run stays small enough for the team room.
export const MODES = { full: ['Full match', 'Auto 0:30, change 0:08, teleop 2:00'], auto: ['Auto only', '0:30'], tele: ['Teleop only', '2:00'], drill: ['Drill', 'No clock. Shooting or driving practice'] };
export const LEN = { full: [30, 38, 158], auto: [30, 30, 30], tele: [0, 0, 120], drill: [0, 0, 0] };      // end of auto, start of teleop, end (0 = never)
export const DID = [['works', 'The auto did what it should'], ['leave', 'LEAVE'], ['parkA', 'PARK in auto'], ['parkE', 'PARK at the end']], YES = ['No', 'Yes'];
export const WRONG = ['Intake', 'Jam', 'Turret', 'Flywheel', 'Camera', 'Drive', 'Battery', 'Driver', 'Broke down'];
const PTS = { tip: 20, leave: 3, parkA: 5, parkE: 5 }, BALLS = 8;      // POLLEN for one TIP (Field Setup Guide 12.3)
const mid = L => L.length ? [...L].sort((a, b) => a - b)[Math.floor((L.length - 1) / 2)] : null, avg = L => L.length ? L.reduce((a, b) => a + b, 0) / L.length : null;

export const newId = (now, dev) => now.toString(36) + dev.slice(0, 3), okId = s => /^[a-z0-9]{6,10}\w{3}$/.test(s);
export function phase(mode, s) {                            // where the clock of a match is after s seconds: { name, left, auto, over }
  const [a, b, end] = LEN[mode]; if (!end) return { name: 'Drill', left: s, auto: false, over: s > 258 };
  return s < a ? { name: 'Auto', left: a - s, auto: true } : s < b ? { name: 'Change over', left: b - s, auto: true } : s < end ? { name: 'Teleop', left: end - s, auto: false } : { name: 'Time', left: 0, auto: mode === 'auto', over: true };
}
const code = s => Math.max(0, Math.min(1295, Math.round(s * 5))).toString(36).padStart(2, '0');
export const tap = (r, c, s) => { if (r.log.length >= 400) return; r.log += phase(r.mode, s).auto ? c : c.toUpperCase(); r.when += code(s); };
export const untap = r => { r.log = r.log.slice(0, -1); r.when = r.when.slice(0, -2); };

export function stats(r) {
  const T = [...r.log].map((c, i) => [c, parseInt(r.when.slice(2 * i, 2 * i + 2), 36) / 5]), n = s => T.filter(([c]) => s.includes(c)).length, ball = T.filter(([c]) => 'imIM'.includes(c)), tele = ball.filter(([c]) => 'IM'.includes(c)).map(x => x[1]);
  const load = []; for (const [, t] of ball.filter(([c]) => 'IM'.includes(c))) load.length && t - load.at(-1).at(-1) < 3 ? load.at(-1).push(t) : load.push([t]);      // balls less than 3 s apart = one load
  const full = r.mode === 'full', tips = n('tT'), autoTips = n('t');
  return { in: n('iI'), all: ball.length, autoIn: n('i'), autoAll: n('im'), teleIn: n('I'), teleAll: tele.length, tips, autoTips, hit: ball.length ? n('iI') / ball.length : null, loads: load.length,
    cycle: mid(load.slice(1).map((l, i) => l[0] - load[i][0])), gap: mid(load.flatMap(l => l.slice(1).map((t, i) => t - l[i]))),
    points: PTS.tip * tips + (r.mode === 'tele' || r.mode === 'drill' ? 0 : PTS.leave * (r.leave || 0) + PTS.parkA * (r.parkA || 0)) + (full || r.mode === 'tele' ? PTS.parkE * (r.parkE || 0) : 0) };
}
export const ours = (runs, team) => Object.entries(runs).filter(([, r]) => r.team === team).map(([id, r]) => ({ id, ...r, s: stats(r) })).sort((a, b) => b.at - a.at);      // newest first

// the last runs against the runs before them
export function trend(L, n = 5) {
  const F = L.filter(r => r.mode !== 'drill'), part = A => { const full = A.filter(r => r.mode === 'full'), tele = A.filter(r => r.mode !== 'auto'), auto = A.filter(r => r.mode !== 'tele'), all = A.reduce((x, r) => x + r.s.all, 0), yes = k => { const q = auto.filter(r => r[k] !== undefined); return q.length ? avg(q.map(r => r[k])) : null; };
    return { n: A.length, full: full.length, points: avg(full.map(r => r.s.points)), tips: avg(full.map(r => r.s.tips)), hit: all ? A.reduce((x, r) => x + r.s.in, 0) / all : null, cycle: mid(tele.map(r => r.s.cycle).filter(x => x !== null)), gap: mid(A.map(r => r.s.gap).filter(x => x !== null)), auto: yes('works') }; };
  return { now: part(F.slice(0, n)), before: F.length > n ? part(F.slice(n, 2 * n)) : null };
}

// What costs the most points in one match? Worked out from the last runs. [what, points a match, why]
export function costs(L, n = 10) {
  const F = L.filter(r => r.mode !== 'drill').slice(0, n), A = F.filter(r => r.mode !== 'tele'), T = F.filter(r => r.mode !== 'auto'), out = [], share = (R, k) => { const q = R.filter(r => r[k] !== undefined); return q.length ? [q.filter(r => !r[k]).length, q.length] : [0, 0]; }, per = PTS.tip / BALLS;
  const miss = (avg(A.map(r => r.s.autoAll - r.s.autoIn)) || 0) + (avg(T.map(r => r.s.teleAll - r.s.teleIn)) || 0), all = F.reduce((x, r) => x + r.s.all, 0), inn = F.reduce((x, r) => x + r.s.in, 0);
  if (miss > .2) out.push(['Shoot better', miss * per, `${all - inn} of ${all} balls missed`]);
  const [bad, of] = share(A, 'works'), good = A.filter(r => r.works === 1), worth = r => PTS.tip * r.s.autoTips + PTS.leave * (r.leave || 0) + PTS.parkA * (r.parkA || 0);
  if (bad && good.length) { const d = avg(good.map(worth)) - avg(A.filter(r => r.works === 0).map(worth)); if (d > 0) out.push(['Make the auto safe', d * bad / of, `it failed in ${bad} of ${of} runs`]); } else if (bad) out.push(['Make the auto safe', null, `it failed in all ${of} runs`]);
  for (const [k, what, R] of [['parkE', 'PARK at the end', T], ['parkA', 'PARK in auto', A], ['leave', 'LEAVE', A]]) { const [no, m] = share(R, k); if (no) out.push([what, PTS[k] * no / m, `missed in ${no} of ${m} runs`]); }
  const cyc = mid(T.map(r => r.s.cycle).filter(x => x !== null)), tin = avg(T.map(r => r.s.teleIn)); if (cyc > 6 && tin) out.push(['Be 2 s faster in each cycle', tin * (cyc / (cyc - 2) - 1) * per, `one cycle takes ${Math.round(cyc)} s now`]);
  const ok = F.filter(r => r.mode === 'full' && !r.wrong?.length), base = ok.length > 1 ? avg(ok.map(r => r.s.points)) : null;
  WRONG.forEach((w, i) => { const q = F.filter(r => r.wrong?.includes(i)); if (!q.length) return; const f = q.filter(r => r.mode === 'full'), d = base !== null && f.length ? (base - avg(f.map(r => r.s.points))) * q.length / F.length : null; out.push([`Fix: ${w}`, d > 0 ? d : null, `trouble in ${q.length} of ${F.length} runs`, q.length]); });
  return out.sort((a, b) => (b[1] ?? (b[3] || 0) / 10) - (a[1] ?? (a[3] || 0) / 10));      // no points known: after everything that has some
}
export const honest = L => { const F = L.filter(r => r.mode === 'full').slice(0, 6); return F.length < 3 ? null : { tips: Math.max(0, Math.min(8, Math.round(avg(F.map(r => r.s.tips))))), n: F.length }; };      // for our own forecasts: the average, not the best run

// a run from a teammate: only what we know, only in the right form
export function clean(x) {
  if (!x || typeof x !== 'object' || !(x.at > 0) || !Number.isInteger(x.team) || x.team < 1 || x.team > 1e6 || !Object.hasOwn(MODES, x.mode) || !/^[imtIMT]{0,400}$/.test(x.log) || !/^[a-z0-9]*$/.test(x.when) || x.when.length !== 2 * x.log.length) return null;
  const r = { team: x.team, mode: x.mode, at: +x.at, log: x.log, when: x.when }; for (const [k] of DID) if (x[k] === 0 || x[k] === 1) r[k] = x[k];
  if (Array.isArray(x.wrong)) { const w = WRONG.map((_, i) => i).filter(i => x.wrong.includes(i)); if (w.length) r.wrong = w; } if (typeof x.who === 'string' && x.who.trim()) r.who = x.who.slice(0, 20); if (typeof x.text === 'string' && x.text.trim()) r.text = x.text.slice(0, 300); return r;
}
