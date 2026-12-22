// The match sheet: what one scout saw of one robot in one match. sheets = { event: { match id: { team: sheet } } }
// sheet = { log, at, and the answers below as numbers }. log has one letter for each launch: i = in, m = miss, small in auto, big in teleop.
export const ASK = [
  ['auto', 'Does the autonomous work?', ['Yes', 'No']], ['kind', 'What does it launch?', ['Pollen', 'Nectar', 'Both']], ['flower', 'Scores in the FLOWER', ['None', 'Pollen', 'Nectar', 'Both']],
  ['role', 'Role', ['Scorer', 'Defender', 'Mixed']], ['broke', 'Broke down in this match', ['No', 'Yes']], ['drive', 'Driving', ['1 bad', '2', '3 fine', '4', '5 great']],
];
export const FOULS = [['minor', 'Minor fouls'], ['major', 'Major fouls']];

export function count(s) {
  const n = c => [...(s?.log || '')].filter(x => x === c).length, a = n('i'), am = n('m'), t = n('I'), tm = n('M');
  return { autoIn: a, auto: a + am, teleIn: t, tele: t + tm, in: a + t, all: a + am + t + tm };
}

// how much of the balls the first robot of an alliance put in, 0..1. Needs a sheet of both partners.
export function counted(sheets, ev, id, ts) {
  const s = ts.map(t => sheets?.[ev]?.[id]?.[t]); if (!s[0] || !s[1]) return undefined;
  const [a, b] = s.map(x => count(x).in); return a + b >= 3 ? a / (a + b) : undefined;
}

// everything that we saw of one robot, in one line of numbers
export function summary(sheets, t) {
  const L = Object.values(sheets).flatMap(e => Object.values(e).map(m => m[t]).filter(Boolean)); if (!L.length) return null;
  const c = L.map(count), sum = f => L.reduce((x, s, i) => x + (f(s, c[i]) || 0), 0), rate = (k, v) => { const A = L.filter(s => s[k] !== undefined); return A.length ? A.filter(s => s[k] === v).length / A.length : null; }, drive = L.filter(s => s.drive !== undefined), all = sum((s, c) => c.all);
  const most = k => { const n = {}; for (const s of L) if (s[k] !== undefined) n[s[k]] = (n[s[k]] || 0) + 1; const x = Object.entries(n).sort((a, b) => b[1] - a[1])[0]; return x ? ASK.find(a => a[0] === k)[2][x[0]] : null; };
  return { n: L.length, in: sum((s, c) => c.in) / L.length, autoIn: sum((s, c) => c.autoIn) / L.length, hit: all ? sum((s, c) => c.in) / all : null, auto: rate('auto', 0), broke: L.filter(s => s.broke === 1).length, fouls: (sum(s => s.minor) + sum(s => s.major)) / L.length,
    drive: drive.length ? drive.reduce((a, s) => a + s.drive + 1, 0) / drive.length : null, kind: most('kind'), flower: most('flower'), role: most('role') };
}

// a sheet from a teammate's link: only what we know, only in the right form
export function clean(x) {
  if (!x || typeof x !== 'object' || !(x.at > 0)) return null; const s = { log: /^[imIM]{0,400}$/.test(x.log) ? x.log : '', at: +x.at };
  for (const [k, , o] of ASK) if (Number.isInteger(x[k]) && x[k] >= 0 && x[k] < o.length) s[k] = x[k];
  for (const [k] of FOULS) if (Number.isInteger(x[k]) && x[k] > 0 && x[k] < 100) s[k] = x[k];
  return s;
}
